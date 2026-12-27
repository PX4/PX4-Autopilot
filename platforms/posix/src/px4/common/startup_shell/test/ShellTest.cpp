/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file ShellTest.cpp
 *
 * The shell has to do what dash does, the /bin/sh of Debian and Ubuntu. constructs.txt has the results of dash for many small
 * scripts. The other tests here are for what it cannot show: the syntax tree, the interface for the program that runs
 * scripts, PX4's startup scripts, the paths of Windows, and the few places where dash does not follow the standard.
 */

#include "../expansion.h"
#include "../parser.h"
#include "../shell.h"
#include "../utilities.h"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <dirent.h>
#include <fcntl.h>
#include <filesystem>
#include <regex>
#include <set>
#include <sys/resource.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

using namespace px4_shell;

namespace
{

#ifdef _WIN32
constexpr char slow_program[] = "C:/Windows/System32/ping.exe -n 100 127.0.0.1 >/dev/null";
#else
constexpr char slow_program[] = "/bin/sleep 100";
#endif

std::string describe(const Command &command);

/** Unquoted text as it is, quoted text in double quotes, and what is expanded in the form of the script. */
std::string describe(const Word &word)
{
	std::string result;

	for (const Part &part : word) {
		std::string text = part.text;

		if (part.type == Part::Type::Parameter) {
			const std::string operation = part.operation == '\0' ? "" : std::string(part.variant ? "2" : "1") + part.operation;
			text = "${" + text + operation + describe(part.word) + "}";

		} else if (part.type == Part::Type::Command) {
			text = "$" + (part.command ? describe(*part.command) : "()");

		} else if (part.type == Part::Type::Arithmetic) {
			text = "$((" + describe(part.word) + "))";
		}

		result += part.quoted ? "\"" + text + "\"" : text;
	}

	return result;
}

/** The kind of a command and all of its parts, in parentheses. */
std::string describe(const Command &command)
{
	static const char *const types[] {
		"", "pipe", "not", "and-or", "background", "list", "subshell", "if", "while", "until", "for", "case", "function"
	};
	Words parts{types[static_cast<int>(command.type)], command.name};

	for (const Assignment &assignment : command.assignments) { parts.push_back(assignment.name + "=" + describe(assignment.value)); }

	for (const Word &word : command.words) { parts.push_back(describe(word)); }

	for (size_t i = 0; i < command.commands.size(); ++i) {
		if (i > 0 && !command.operators.empty()) { parts.push_back(command.operators.substr(i - 1, 1)); }

		parts.push_back(describe(*command.commands[i]));
	}

	for (const CaseItem &item : command.items) {
		for (const Word &pattern : item.patterns) { parts.push_back("|" + describe(pattern)); }

		parts.push_back(item.commands ? describe(*item.commands) : "()");
		parts.emplace_back(item.falls_through ? ";&" : "");
	}

	for (const Redirection &redirection : command.redirections) {
		parts.push_back(std::to_string(redirection.descriptor) + redirection.operation + describe(*redirection.target));
	}

	std::string result;

	for (const std::string &part : parts) { result += (result.empty() || part.empty() ? "" : " ") + part; }

	return "(" + result + ")";
}

/** All commands of a script, and the problem that ends it if there is one. */
std::string parse(const std::string &script, const Aliases &aliases = {})
{
	Parser parser(script, aliases);
	std::string result;

	while (const CommandPointer command = parser.next_command()) { result += describe(*command); }

	if (const Problem *const problem = parser.problem()) {
		result += std::to_string(problem->line) + (problem->unsupported ? ": unsupported " : ": ") + problem->message;
	}

	return result;
}

/** Runs scripts that are written to a file in a directory of their own. */
class ShellTest : public ::testing::Test
{
protected:
	struct Result {
		int status;
		std::string output;
		std::string error;
	};

	void SetUp() override
	{
		std::string directory = "/tmp/shell-test-XXXXXX";
		ASSERT_NE(mkdtemp(directory.data()), nullptr);
		_former_directory = working_directory();
		ASSERT_EQ(chdir(PX4_SOURCE_DIR), 0);
		_source = working_directory(); // on Windows with the drive
		ASSERT_EQ(chdir(directory.c_str()), 0);
		_directory = working_directory(); // without links
		signal(SIGPIPE, SIG_IGN); // as in PX4
	}

	void TearDown() override
	{
		EXPECT_EQ(chdir(_former_directory.c_str()), 0);
		remove_all(_directory);
	}

	/** Removes a file, or a directory and what is in it, but never what a link leads to (std::filesystem of MinGW does). */
	static void remove_all(const std::string &path)
	{
		struct stat status {};
		ASSERT_EQ(lstat(path.c_str(), &status), 0) << path;
		Words names;

		if (DIR *const directory = S_ISDIR(status.st_mode) ? opendir(path.c_str()) : nullptr) {
			while (const dirent *const entry = readdir(directory)) { names.emplace_back(entry->d_name); }

			closedir(directory);
		}

		for (const std::string &name : names) {
			if (name != "." && name != "..") { remove_all(path + "/" + name); }
		}

		EXPECT_EQ(remove(path.c_str()), 0) << path;
	}

	std::string file(const std::string &name) const { return _directory + "/" + name; }
	std::string source(const std::string &name) const { return _source + "/" + name; }

	std::string write(const std::string &name, const std::string &text) const
	{
		FILE *const stream = fopen(file(name).c_str(), "w");
		EXPECT_EQ(fwrite(text.data(), 1, text.size(), stream), text.size());
		EXPECT_EQ(fclose(stream), 0);
		return file(name);
	}

	static std::string read(FILE *stream)
	{
		std::string text;
		EXPECT_NE(stream, nullptr);
		EXPECT_EQ(fseek(stream, 0, SEEK_SET), 0);

		for (int c = 0; (c = fgetc(stream)) != EOF;) { text += char(c); }

		fclose(stream);
		return text;
	}

	static std::string working_directory()
	{
		std::vector<char> name(4096);
		EXPECT_NE(getcwd(name.data(), name.size()), nullptr);
		return name.data();
	}

	static Result run_file(Shell &shell, const std::string &name, const Words &environment, const Words &arguments)
	{
		FILE *const input = fopen("/dev/null", "r");
		FILE *const output = tmpfile();
		FILE *const error = tmpfile();

		// Programs get copies of the three, and nothing that ctest has left open
		for (int descriptor = 3; descriptor < 32; ++descriptor) { fcntl(descriptor, F_SETFD, FD_CLOEXEC); }

		const int status = shell.run_script(name, arguments, environment, {fileno(input), fileno(output), fileno(error)});
		fclose(input);
		return {status, read(output), read(error)};
	}

	/** Runs a script from the files script0, script1 and so on. */
	Result run(Shell &shell, const std::string &script, const Words &environment = {}, const Words &arguments = {})
	{
		return run_file(shell, write("script" + std::to_string(_count++), script), environment, arguments);
	}

	Result run(const std::string &script, const Words &environment = {}, const Words &arguments = {})
	{
		Shell shell{Host()};
		return run(shell, script, environment, arguments);
	}

	/** Runs a script of constructs.txt in a directory of its own and returns the line with its result. */
	std::string run_construct(const std::string &script, const Words &environment)
	{
		const std::string name = std::to_string(_count++);
		EXPECT_EQ(mkdir(name.c_str(), 0777), 0);
		write(name + "/script", script);
		EXPECT_EQ(chdir(name.c_str()), 0);
		const auto start = std::chrono::steady_clock::now();
		Shell shell({nullptr, [start] { return std::chrono::steady_clock::now() - start > std::chrono::seconds(20); }});
		const Result result = run_file(shell, "script", environment, {"first", "second one"});
		EXPECT_EQ(chdir(_directory.c_str()), 0);

		if (result.status == 2 && result.error.find(": not supported, set PX4_SH") != std::string::npos) { return "refused"; }

		std::string line = std::to_string(result.status) + (result.error.empty() ? " \"" : " error \"");

		for (const char c : std::regex_replace(result.output, std::regex(file(name)), "<directory>")) {
			char code[8];
			snprintf(code, sizeof(code), c == '\n' ? "\\n" : c >= 0 && c < ' ' ? "\\%03o" : "%c", c);
			line += code;
		}

		return line + "\"";
	}

private:
	std::string _former_directory;
	std::string _directory;
	std::string _source;
	std::atomic<int> _count{0};
};

} // namespace

TEST_F(ShellTest, SmallScriptsDoWhatDashDoes)
{
	std::string text = read(fopen(source("platforms/posix/src/px4/common/startup_shell/test/constructs.txt").c_str(), "r"));
	const Words inside{"PATH=/nowhere", "HOME=/home/px4", "LANG=C"};
	const Words dash{"PATH=/usr/bin:/bin", "HOME=/home/px4", "LANG=C", "PX4_SH=/bin/dash"};
	int count = 0;

	for (size_t start = text.find("\n#### ") + 6, next = 0; next != std::string::npos; start = next + 6, ++count) {
		// GIVEN: a script and the result that is written down for it
		next = text.find("\n#### ", start);
		const std::string entry = text.substr(start, next - start);
		const size_t script = entry.find('\n') + 1;
		const size_t result = entry.find("\n==> ") + 1;
		const std::string title = entry.substr(0, script - 1);
		const std::string expected = entry.substr(result + 4, entry.find('\n', result) - result - 4);

		if (ON_WINDOWS && title.compare(0, 6, "unix: ") == 0) { continue; }

		// Permissions don't hold for root, as which the tests run in PX4's container
		if ((ON_WINDOWS || geteuid() == 0) && title.compare(0, 6, "user: ") == 0) { continue; }

		// WHEN: it runs without any program in PATH
		// THEN: it has this result
		EXPECT_EQ(run_construct(entry.substr(script, result - script), inside), expected) << title;

#ifdef __linux__

		// WHEN: dash runs it with the programs of the system
		// THEN: it has this result too
		if (expected != "refused" && access("/bin/dash", X_OK) == 0) {
			signal(SIGPIPE, SIG_DFL);
			EXPECT_EQ(run_construct(entry.substr(script, result - script), dash), expected) << "dash: " << title;
			signal(SIGPIPE, SIG_IGN);
		}

#endif
	}

	EXPECT_GT(count, 400);
}

// Windows has no other shell, so a script that needs one has to be noticed here
TEST_F(ShellTest, StartupScriptsNeedNoOtherShell)
{
	const std::regex problem("[0-9]: (unsupported|syntax error).*$");
	const std::regex command("\\(([^ ()]+)");
	const std::set<std::string> not_on_windows{"px4-rc.gzsim", "px4-rc.rotorpy", "px4-rc.zenoh"}; // free to use any program

	for (const char *const directory : {"ROMFS/px4fmu_common/init.d-posix", "posix-configs/SITL"}) {
		for (const auto &entry : std::filesystem::recursive_directory_iterator(source(directory))) {
			// GIVEN: a file with a script that px4.exe runs
			if (!entry.is_regular_file() || entry.path().extension() == ".txt"
			    || not_on_windows.count(entry.path().filename().string()) > 0) { continue; }

			// WHEN: the shell reads it, with all the branches that do not run below
			const std::string tree = parse(read(fopen(entry.path().generic_string().c_str(), "r")));

			// THEN: it knows the syntax and the commands
			EXPECT_FALSE(std::regex_search(tree, problem)) << entry.path() << tree;

			for (std::sregex_iterator name(tree.begin(), tree.end(), command), end; name != end; ++name) {
				EXPECT_FALSE(is_standard_utility((*name)[1])) << entry.path() << " needs " << (*name)[1]
						<< ". On Windows px4 runs this script itself, with the commands in builtins.cpp and programs.cpp only";
			}
		}
	}

	const std::string alias = read(fopen(source("platforms/posix/src/px4/common/px4-alias.sh_in").c_str(), "r"));
	write("px4-alias.sh", std::regex_replace(alias, std::regex("\\$\\{alias_string\\}"), ""));

	if (symlink(source("ROMFS/px4fmu_common").c_str(), "etc") != 0) { GTEST_SKIP() << "Windows does not let every user make a link"; }

	for (const auto &entry : std::filesystem::directory_iterator(source("ROMFS/px4fmu_common/init.d-posix/airframes"))) {
		const std::string name = entry.path().filename().string();
		const std::string number = name.substr(0, name.find('_'));

		if (name.find("_gz_") != std::string::npos || name.find("_gazebo-classic_") != std::string::npos) { continue; }

		for (const int answer : {0, 1}) {
			// GIVEN: PX4 with commands that all succeed or all fail, and with the parameter for an airframe
			Host host;
			host.run_command = [answer, number](const auto & words, int output, int &status) {
				if (words.size() > 1 && words[1] == "show") { EXPECT_GT(::write(output, number.data(), number.size()), 0); }

				status = answer;
				return !is_standard_utility(words[0]);
			};
			Shell shell(host);

			// WHEN: it starts
			const Result result = run_file(shell, "etc/init.d-posix/rcS", {"PATH=.", "PX4_SYS_AUTOSTART=" + number}, {"0"});

			// THEN: the scripts use nothing that the shell does not have
			EXPECT_EQ(result.error.find("not supported"), std::string::npos) << name << ": " << result.error;
		}
	}
}

// The grammar of XCU 2.10.2, production by production
TEST_F(ShellTest, EachProductionOfTheGrammarHasItsTree)
{
	// GIVEN: a script for each alternative of a production, and the tree that it stands for
	const std::pair<const char *, const char *> cases[] {
		{"", ""},                                                       // program
		{"\n\n a \n\nb;\n", "(a)(b)"},                                  // complete_commands
		{"a;b &c&", "(list (a) (background (b)) (background (c)))"},    // complete_command, list, separator_op
		{"a&&b||\n\nc", "(and-or (a) & (b) | (c))"},                    // and_or
		{"a&&! b|c", "(and-or (a) & (not (pipe (b) (c))))"},            // pipeline
		{"a|\n\nb|c", "(pipe (a) (b) (c))"},                            // pipe_sequence
		{"(a)>b <c", "(subshell (a) 1>b 0<c)"},                         // command, redirect_list
		{"( \n a;\nb&\n )", "(subshell (list (a) (background (b))))"},  // subshell, compound_list, term, separator
		{"for i do a;done", "(for i \"${@}\" (a))"},                    // for_clause
		{"for i;do a;done", "(for i \"${@}\" (a))"},
		{"for i\n do a;done", "(for i \"${@}\" (a))"},
		{"for i in;do a;done", "(for i (a))"},
		{"for i\n in a b\n\n do c;done", "(for i a b (c))"},            // wordlist, sequential_sep
		{"case a in esac", "(case a)"},                                 // case_clause
		{"case a in\n b) c;;\n (d|e) ;; f) g;& h)\n esac", "(case a |b (c) |d |e () |f (g) ;& |h ())"}, // case_list, case_item
		{"case a in (esac) b; esac", "(case a |esac (b))"},             // pattern_list
		{"case a in b) c\n esac", "(case a |b (c))"},                   // case_item_ns
		{"if a;then b;fi", "(if (a) (b))"},                             // if_clause
		{"if a;then b;elif c\n then d;else e;fi", "(if (a) (b) (c) (d) (e))"}, // else_part
		{"while a;do b;done", "(while (a) (b))"},                       // while_clause
		{"until a\ndo b\ndone", "(until (a) (b))"},                     // until_clause, do_group
		{"a()\n { b;} >c", "(function a (list (b) 1>c))"},              // function_definition, function_body
		{"a()(b)", "(function a (subshell (b)))"},                      // fname
		{"{ a;b;}", "(list (list (a) (b)))"},                           // brace_group
		{"a=1 >b c=2 d e=3 <f g", "(a=1 c=2 d e=3 g 1>b 0<f)"},         // simple_command, cmd_prefix, cmd_word, cmd_suffix
		{"a=1", "(a=1)"},
		{">a", "(1>a)"},
		{"a<b 2>c 3>>d 4<&5 6>&- 7<>e 8>|f", "(a 0<b 2>c 3>>d 4<&5 6>&- 7<>e 8>|f)"}, // io_redirect, io_file
		{"a <<b 3<<-c\nd\nb\n\te\n\tc\nf", "(a 0<<\"d\n\" 3<<\"e\n\")(f)"}, // io_here
	};

	for (const auto &[script, tree] : cases) {
		// WHEN: the script is read
		// THEN: it has this tree
		EXPECT_EQ(parse(script), tree) << script;
	}
}

TEST_F(ShellTest, WordsKnowWhatIsQuoted)
{
	// GIVEN: words, and their parts. Quoted ones are in double quotes, 1 and 2 stand for ${a-b} and ${a:-b}
	const std::pair<const char *, const char *> cases[] {
		{"a'b c'd\\ e\"f\"", "(a\"b c\"d\" \"e\"f\")"},
		{"\"\" '' a\"\"", "(\"\" \"\" a\"\")"},
		{"$a${b}\"$c\"$1$10$@", "(${a}${b}\"${c}\"${1}${1}0${@})"},
		{"${a-b c} ${a:+\"$b\"} ${a##*b} \"${a%'c'}\"", "(${a1-b c} ${a2+\"${b}\"} ${a2#*b} \"${a1%\"c\"}\")"},
		{"${#a} ${#} ${#-} ${#-b} ${#:?b}", "(${a1l} ${#} ${-1l} ${#1-b} ${#2?b})"},
		{"${a/b} ${} ${a:b}", "(${a1!b} ${1!} ${a1!b})"},
		{"$(a;b)`c`$() \"$(d \"e\")\"", "($(list (a) (b))$(c)$() \"$(d \"e\")\")"},
		{"$((a+(b))) \"$(($c))\"", "($((\"a+(b)\")) \"$((\"${c}\"))\")"},
		{"a\\\nb $\\\n{c\\\n} 'd\\\ne'", "(ab ${c} \"d\\\ne\")"},
		{"a=b\"c\" \"d\"=e f==g", "(a=b\"c\" \"d\"=e f==g)"},
		{"a <<b\n$c \\$d \"$(e)\"\nb\n", "(a 0<<\"${c}\"\" $d \"\"\"$(e)\"\"\"\n\")"},
		{"a <<'b'\n$c \\$d\nb\n", "(a 0<<\"$c \\$d\n\")"},
	};

	for (const auto &[script, tree] : cases) {
		// WHEN: the script is read
		// THEN: its words have these parts
		EXPECT_EQ(parse(script), tree) << script;
	}
}

TEST_F(ShellTest, ProblemsHaveALineAndEndTheScript)
{
	// GIVEN: scripts that are wrong, or that this shell cannot run, after a command that is right
	const std::pair<const char *, const char *> cases[] {
		{"fi", "2: syntax error: unexpected word fi"},
		{"a )", "2: syntax error: unexpected operator )"},
		{"\nif a\nthen b", "4: syntax error: unexpected end of file"},
		{"for a.b in c; do d; done", "2: syntax error: unexpected word a.b"},
		{"while a do", "2: syntax error: unexpected end of file"},
		{"case a in |) b;; esac", "2: syntax error: unexpected operator |"},
		{"a() b", "2: syntax error: unexpected word b"},
		{"a >\n", "2: syntax error: unexpected newline"},
		{"\n'b\nc", "4: missing '"},
		{"\"a\n", "3: missing \""},
		{"${a", "2: missing }"},
		{"`a", "2: missing `"},
		{"$((a)", "2: missing ))"},
		{"$(a", "2: syntax error: unexpected end of file"},
		{"a 12>b", "2: unsupported file descriptor 12"},
		{"$'a'", "2: unsupported $'...'"},
		{"$(a <<b)\nb", "2: unsupported a here-document that starts after its command substitution"},
	};

	for (const auto &[script, problem] : cases) {
		// WHEN: the script is read
		// THEN: the command in front of the problem is there, and nothing after it
		EXPECT_EQ(parse(std::string("ok\n") + script), std::string("(ok)") + problem) << script;
	}
}

TEST_F(ShellTest, DeepNestingIsAProblemAndNotACrash)
{
	for (const char *const opening : {"(", "{ ", "$(", "${a-", "\"$(", "a()(", "if ", "$(("}) {
		// GIVEN: a construct that contains itself 100000 times
		std::string script;

		while (script.size() < 100000) { script += opening; }

		// WHEN: it is read
		const std::string result = parse(script);

		// THEN: there is a problem
		EXPECT_NE(result.find(": "), std::string::npos) << opening;
	}

	const std::string grow = "for i in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15; do a=$a$a; done; ";

	for (const std::string &script : {std::string("f() { f; }; f"), "a=x; " + grow + "echo x | grep $a"}) {
		// GIVEN: a function that calls itself for ever, and an expression of 32768 characters
		// WHEN: they run
		const Result result = run(script + "; echo no");

		// THEN: the script ends with a message
		EXPECT_NE(result.error.find("not supported, set PX4_SH"), std::string::npos) << script;
		EXPECT_EQ(result.output, "") << script;
	}

	// GIVEN: a pattern of 32768 directories, and arithmetic with too many and with many signs
	// WHEN: they run
	// THEN: they have the result of short ones
	EXPECT_EQ(run("a=/x*y; " + grow + "set -- $a; echo ${#1}").output, std::to_string(4 * 32768) + "\n");
	EXPECT_EQ(run("echo $((" + std::string(1000, '-') + "1)); echo no").status, 2);
	EXPECT_EQ(run("echo $((" + std::string(50, '-') + "1))").output, "1\n");
}

TEST_F(ShellTest, AliasesChangeTheNextCommand)
{
	// GIVEN: aliases with several commands, with a blank at the end, and with each other's names
	const Aliases aliases{{"a", "b;c"}, {"d", "e "}, {"f", "g"}, {"g", "f"}, {"h", "{ a"}, {"n", ""}};

	// WHEN: commands use them
	// THEN: the parser sees their values in the places where the standard wants it
	EXPECT_EQ(parse("a x", aliases), "(list (b) (c x))");
	EXPECT_EQ(parse("d f f", aliases), "(e f f)");
	EXPECT_EQ(parse("f a 'f'", aliases), "(f a \"f\")");
	EXPECT_EQ(parse("'f'|x=1 >y f", aliases), "(pipe (\"f\") (x=1 f 1>y))");
	EXPECT_EQ(parse("h; }", aliases), "(list (list (b) (c)))");
	EXPECT_EQ(parse("n\nn x", aliases), "(list)(x)");
}

TEST_F(ShellTest, ArithmeticHasDefinedResultsForAllNumbers)
{
	// GIVEN: expressions that overflow or that ISO C leaves undefined
	// WHEN: they are expanded
	// THEN: the results wrap around, and nothing crashes (dash does for the first two)
	EXPECT_EQ(run("a=$((-9223372036854775807-1)); echo $((a/-1)) $((a%-1)) $((-a)) $((a-1))").output,
		  "-9223372036854775808 0 -9223372036854775808 9223372036854775807\n");
	EXPECT_EQ(run("echo $((1<<64)) $((1<<-1)) $((1>>65)) $((-1>>63))").output, "1 -9223372036854775808 0 -1\n");
}

// Where the shells of Debian and Ubuntu have mistakes that the standard and other shells do not have
TEST_F(ShellTest, TheStandardDecidesWhereDashIsWrong)
{
	// GIVEN: a subshell with a redirection as the only command of a group with one (dash loses the first redirection)
	// WHEN: it runs
	// THEN: the output is in the file of the subshell
	EXPECT_EQ(run("cd " + file("") + "\n{ (echo a) >f; } >g; cat f; echo b; cat g").output, "a\nb\n");

	// GIVEN: an escaped character after a blank at the end of the input of read (dash loses it)
	EXPECT_EQ(run("printf 'a \\\\b\\n' | { read x; echo \"[$x]\"; }").output, "[a b]\n");

	// GIVEN: a tilde and an empty HOME (dash has no field)
	EXPECT_EQ(run("HOME=; set -- ~; echo $#").output, "1\n");

	// GIVEN: a word with a tilde that is not used (dash takes its substitution for the next one)
	EXPECT_EQ(run("a=1; echo ${a-~$(echo b)}$(echo c)").output, "1c\n");

	// GIVEN: a positional parameter that is a separator (dash merges it with the space between the parameters, bash has 4 fields)
	EXPECT_EQ(run("IFS=:; set -- a : b; set -- $*; echo $#").output, "3\n");

	// GIVEN: set -e and a compound command with a redirection that fails (older dash goes on)
	EXPECT_EQ(run("set -e; { echo a; } </nowhere/f; echo b").output, "");

	// GIVEN: test without the operand of an operator (unspecified, dash calls it false)
	EXPECT_EQ(run("[ -n a -a ]; echo $?; [ a = a -o ]; echo $?").output, "2\n2\n");

	// GIVEN: ;& at the end of a clause (dash does not know it)
	EXPECT_EQ(run("case a in a) echo 1;& b) echo 2;; c) echo 3;; esac").output, "1\n2\n");
}

TEST_F(ShellTest, MessagesNameTheFileAndTheLine)
{
	// GIVEN: a function in one file that fails when another file calls it
	const std::string functions = write("functions", "\nf() {\n\tcd /nowhere\n}\n");

	// WHEN: the script runs
	const Result result = run(". " + functions + "\n\nf\nnothing; eval '\nnothing'\n. " + functions + "x\necho no");

	// THEN: each message has the place of the command that failed, and the missing file ends the script
	EXPECT_EQ(result.error, functions + ":3: cd: cannot change to /nowhere\n"
		  + file("script0") + ":4: nothing: not found\n" + file("script0") + ":5: nothing: not found\n"
		  + file("script0") + ":6: cannot open " + functions + "x: No such file or directory\n");
	EXPECT_EQ(result.status, 2);
	EXPECT_EQ(result.output, "");
}

TEST_F(ShellTest, WhatItCannotDoEndsTheWholeScript)
{
	static const char *const commands[] {
		"trap : EXIT", "(trap : EXIT); echo no", "a=$(trap : EXIT) || echo no", "trap : EXIT | cat; echo no",
		"{ trap : EXIT; } 2>/dev/null; echo no", "echo no $(trap : EXIT)", "echo no >f$(trap : EXIT)", "no=$(trap : EXIT) echo no",
		"f() { trap : EXIT; }; f || echo no", "trap : EXIT & wait; echo no"
	};

	for (const char *const command : commands) {
		// GIVEN: a script that needs something that the shell does not have, also where an error would be hidden
		// WHEN: it runs
		const Result result = run(std::string("echo yes\n") + command);

		// THEN: it ends there, with the place, the reason, and what the user can do
		EXPECT_EQ(result.output, "yes\n") << command;
		EXPECT_NE(result.error.find(":2: trap: not supported, set PX4_SH to use an external shell\n"), std::string::npos)
				<< command;
		EXPECT_EQ(result.status, 2) << command;
	}
}

TEST_F(ShellTest, CommandsOfTheHostRunInTheProcess)
{
	// GIVEN: a program with a command that prints its arguments and returns their number
	Host host;
	host.run_command = [](const auto & words, int output, int &status) {
		std::string text;

		for (const std::string &word : words) { text += "[" + word + "]"; }

		status = int(words.size()) + 255;
		return words[0] == "px4-echo" && ::write(output, text.data(), text.size()) == ssize_t(text.size());
	};
	Shell shell(host);

	// WHEN: a script calls it with the constructs that PX4's scripts use
	const Result result = run(shell, "n=3; alias e='px4-echo --instance $n'\n"
				  "e; echo $?; a=$(e \"b  c\" ''); echo \"$? $a\"; if e; then echo f; fi; e & wait; e | cat; px4-none; echo $?");

	// THEN: the command has the words of the script, its output goes where the script wants it, and its status has 8 bits
	EXPECT_EQ(result.output, "[px4-echo][--instance][3]2\n4 [px4-echo][--instance][3][b  c][]\n"
		  "[px4-echo][--instance][3][px4-echo][--instance][3][px4-echo][--instance][3]127\n");
}

TEST_F(ShellTest, TheStopFlagEndsAScript)
{
	const std::string program = slow_program;
	const std::string scripts[] {
		"sleep 100", "while :; do :; done", program, "sleep 100 | cat", "echo $(sleep 100)", "sleep 100 & wait",
		program + " & wait", "(sleep 100)", program + " | read x", "f() { sleep 100; }; f"
	};

	for (const std::string &script : scripts) {
		// GIVEN: a script that does not end by itself
		std::atomic<bool> stop{false};
		Host host;
		host.stop = [&stop] { return stop.load(); };
		Shell shell(host);
		std::thread thread([&stop] {
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
			stop = true;
		});

		// WHEN: another thread stops it
		const auto start = std::chrono::steady_clock::now();
		const Result result = run(shell, script + "; echo no");
		thread.join();

		// THEN: it ends soon, like a shell after Ctrl+C
		EXPECT_EQ(result.status, 130) << script;
		EXPECT_EQ(result.output, "") << script;
		EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(5)) << script;
	}
}

TEST_F(ShellTest, TwoShellsShareNothing)
{
	// GIVEN: a process with a working directory and an environment
	const std::string directory = working_directory();
	const std::string script =
		"cd $1; export X=$2; alias e=\"echo $2\"; i=0\nf() { e $PWD; }\n"
		"while [ $i -lt 200 ]; do i=$((i+1)); [ \"$(f) $X $(echo $2 | cat)\" = \"$2 $1 $2 $2\" ] || echo wrong; done; echo $X";
	ASSERT_EQ(mkdir(file("first").c_str(), 0777), 0);
	ASSERT_EQ(mkdir(file("second").c_str(), 0777), 0);
	Result results[2];

	// WHEN: two shells run at the same time, each with its own variables, directory, aliases, functions and pipes
	std::thread first([&] { results[0] = run(script, {}, {file("first"), "1"}); });
	std::thread second([&] { results[1] = run(script, {}, {file("second"), "2"}); });
	first.join();
	second.join();

	// THEN: none of them sees anything of the other one, and the process is as it was
	EXPECT_EQ(results[0].output, "1\n");
	EXPECT_EQ(results[1].output, "2\n");
	EXPECT_EQ(working_directory(), directory);
	EXPECT_EQ(getenv("X"), nullptr);
}

TEST_F(ShellTest, CommandsInTheBackgroundCanRunLongerThanTheScript)
{
	const std::string result = file("result");
	{
		// GIVEN: a shell
		Shell shell{Host()};

		// WHEN: a script ends before a command that it has started in the background
		const Result script = run(shell, "{ sleep 0.3; (echo a >" + result + ") & } &\necho b");

		// THEN: the caller goes on
		EXPECT_EQ(script.output, "b\n");
		EXPECT_NE(access(result.c_str(), F_OK), 0);
	}

	// THEN: but the shell object waits for the end of the command, so that no thread of it is left
	EXPECT_EQ(read(fopen(result.c_str(), "r")), "a\n");
}

TEST_F(ShellTest, AMissingScriptIsAnError)
{
	// GIVEN: the name of a script that does not exist, and a directory
	// WHEN: they run
	// THEN: the status is that of a shell
	Shell shell{Host()};
	EXPECT_EQ(shell.run_script(file("none"), {}, {}, {0, -1, -1}), 2);
	EXPECT_EQ(shell.run_script(file(""), {}, {}, {0, -1, -1}), 2);
}

TEST_F(ShellTest, TheWorkingDirectoryKeepsItsName)
{
	// GIVEN: a link to the working directory
	const std::string directory = working_directory();

	if (symlink(directory.c_str(), file("link").c_str()) != 0) { GTEST_SKIP() << "Windows does not let every user do this"; }

	// WHEN: PWD names the working directory by the link, or names something else
	// THEN: the script gets the name only if it is right
	EXPECT_EQ(run("pwd", {"PWD=" + file("link")}).output, file("link") + "\n");
	EXPECT_EQ(run("pwd", {"PWD=/usr"}).output, directory + "\n");
	EXPECT_EQ(run("pwd", {"PWD=."}).output, directory + "\n");
}

TEST(ShellPaths, WindowsHasDrivesAndTwoSeparators)
{
	// GIVEN: PATH as Windows has it, and as a script leaves it that adds a directory in the way of POSIX
	// WHEN: it is split
	// THEN: a colon that belongs to a drive separates nothing
	EXPECT_EQ(split_path("C:\\Windows;D:/px4/bin", true), (Words{"C:\\Windows", "D:/px4/bin"}));
	EXPECT_EQ(split_path("C:\\Windows;C:\\a b:C:/px4/etc:/d:e", true), (Words{"C:\\Windows", "C:\\a b", "C:/px4/etc", "/d", "e"}));
	EXPECT_EQ(split_path("a:/b:c;d::", false), (Words{"a", "/b", "c;d", "", ""}));

	// THEN: programs get it with semicolons, as they expect it
	EXPECT_EQ(native_path("/d/px4:C:\\Windows;C:/a b", true), "/d/px4;C:\\Windows;C:/a b");
	EXPECT_EQ(native_path("a::/b;c:", false), "a::/b;c:");

	// THEN: a path with a drive or a backslash does not depend on the working directory
	EXPECT_TRUE(is_absolute("C:/a", true));
	EXPECT_TRUE(is_absolute("\\\\server\\a", true));
	EXPECT_TRUE(is_absolute("/a", true));
	EXPECT_FALSE(is_absolute("a/b", true));
	EXPECT_FALSE(is_absolute("", true));
	EXPECT_FALSE(is_absolute("C:/a", false));

	// THEN: a carriage return at the end of a line does not belong to the script
	EXPECT_EQ(script_text("a\r\nb\rc\r\n", true), "a\nb\rc\n");
	EXPECT_EQ(script_text("a\r\n", false), "a\r\n");
}

#ifdef _WIN32

TEST_F(ShellTest, ProgramsOfWindowsRun)
{
	// GIVEN: the search path under the name and in the form that Windows gives it
	const Words environment{"Path=C:\\nowhere;C:\\Windows\\System32", "ProgramFiles(x86)=C:/a b"};

	// WHEN: a script calls programs without the .exe of their names, in a pipeline, in another directory and with variables
	const Result result = run("cmd /c 'exit 3'; echo $?; printf 'a\\nb\\n' | findstr b | cat\n"
				  "cd C:/Windows; cmd /c cd; A=x cmd /c 'echo %A% %ProgramFiles(x86)%'", environment);

	// THEN: they get and return what programs of Unix do
	EXPECT_EQ(result.output, "3\nb\nC:\\Windows\r\nx C:/a b\r\n") << result.error;
}

TEST_F(ShellTest, TheShellOfGitRunsAScriptInEveryWindow)
{
	const std::string git = "C:/Program Files/Git/usr/bin/sh.exe";

	if (access(git.c_str(), F_OK) != 0) { GTEST_SKIP() << "Git for Windows is not in its usual place"; }

	// GIVEN: the PATH of a new window, which has no sed, and that of the toolchain, which has the sed of another MSYS2
	for (const std::string &path : {std::string("C:\\Windows\\System32"), std::string(getenv("PATH"))}) {
		// WHEN: a script calls sed as rcS does, and a program of Windows with an argument that looks like a path
		const Result result = run("echo 10040_x | sed -n 's/^\\([0-9]*\\)_x$/\\1/p'; cmd.exe /c 'echo /world/default'",
		{"PX4_SH=" + git, "PATH=" + path});

		// THEN: both get their arguments as they are
		EXPECT_EQ(result.output, "10040\n/world/default\r\n") << path << "\n" << result.error;
	}
}

#else // tests with the programs and limits of Unix

TEST_F(ShellTest, AnotherShellCanRunTheScript)
{
	const std::string script = "echo $0 \"$1\" $2 $X; [ -n \"$PX4_SH\" ] && trap 'exit 7' EXIT";

	for (const std::string program : {"/bin/sh", "sh", "/bin/busybox"}) {
		if (program[0] == '/' && access(program.c_str(), X_OK) != 0) { continue; }

		// GIVEN: PX4_SH with the name of a shell, or of a program that is one if its name is sh
		// WHEN: a script runs that the shell of PX4 cannot run
		const Result result = run(script, {"PX4_SH=" + program, "PATH=/usr/bin:/bin", "X=x"}, {"a  b", "c"});

		// THEN: it has its name, its arguments and its environment, and its status comes back
		EXPECT_EQ(result.output, file("script" + std::string(1, char('0' + (program == "sh") + 2 * (program == "/bin/busybox"))))
			  + " a  b c x\n") << program;
		EXPECT_EQ(result.status, 7) << program << result.error;
	}

	// GIVEN: PX4_SH with the name of something that is not there
	// WHEN: a script runs
	// THEN: it does not run
	EXPECT_EQ(run("echo no", {"PX4_SH=/nowhere/sh"}).status, 127);
	EXPECT_EQ(run("echo no", {"PX4_SH=nothing", "PATH=/usr/bin"}).output, "");
}

TEST_F(ShellTest, ProgramsGetTheExportedVariables)
{
	// GIVEN: an environment with a name that a script cannot use, as Windows has them
	const Words environment{"PATH=/usr/bin:/bin", "ProgramFiles(x86)=C:/a b", "A=a", "B=b"};

	// WHEN: a script changes variables and runs a program
	const Result result = run("A=x; C=c; export D=d; unset B; LC_ALL=C; /usr/bin/env | /usr/bin/sort", environment);

	// THEN: the program has what was exported, and what the script knows nothing of
	EXPECT_EQ(result.output, "A=x\nD=d\nPATH=/usr/bin:/bin\nPWD=" + working_directory() + "\nProgramFiles(x86)=C:/a b\n");
}

TEST_F(ShellTest, AProgramWithoutAnExitStatusFails)
{
	// GIVEN: a process for which the system does not keep the status of its children
	void (*const former)(int) = signal(SIGCHLD, SIG_IGN);

	// WHEN: a script runs a program
	const Result result = run("/bin/sh -c 'exit 0'; echo $?");
	signal(SIGCHLD, former);

	// THEN: the script does not take the unknown status for success
	EXPECT_EQ(result.output, "127\n");
	EXPECT_NE(result.error.find("cannot wait for a program"), std::string::npos);
}

TEST_F(ShellTest, AScriptWithoutResourcesEndsWithAMessage)
{
	// GIVEN: a process that can open one more file, which is the script
	rlimit former {};
	ASSERT_EQ(getrlimit(RLIMIT_NOFILE, &former), 0);
	const std::string script = write("script", "echo a | cat\necho no");
	std::vector<int> descriptors;
	rlimit limit = former;
	limit.rlim_cur = 64;
	ASSERT_EQ(setrlimit(RLIMIT_NOFILE, &limit), 0);
	FILE *const error = tmpfile();

	while (descriptors.empty() || descriptors.back() >= 0) { descriptors.push_back(open("/dev/null", O_RDONLY)); }

	descriptors.pop_back();
	close(descriptors.back());
	descriptors.pop_back();

	// WHEN: it needs a pipe
	Shell shell{Host()};
	const int status = shell.run_script(script, {}, {}, {0, 1, fileno(error)});
	const int status_of_document = shell.run_script(write("script", "cat <<E\nE\necho no"), {}, {}, {0, 1, fileno(error)});

	for (const int descriptor : descriptors) { close(descriptor); }

	setrlimit(RLIMIT_NOFILE, &former);
	const std::string messages = read(error);

	// THEN: it ends there
	EXPECT_EQ(status, 2);
	EXPECT_EQ(status_of_document, 2);
	EXPECT_NE(messages.find(":1: cannot make a pipe: "), std::string::npos) << messages;

#ifdef __GLIBC__
	// GIVEN: a process that cannot start a thread, because its stack would be too large
	pthread_attr_t former_attributes;
	pthread_attr_t attributes;
	ASSERT_EQ(pthread_getattr_default_np(&former_attributes), 0);
	ASSERT_EQ(pthread_attr_init(&attributes), 0);
	ASSERT_EQ(pthread_attr_setstacksize(&attributes, size_t(1) << 50), 0);
	ASSERT_EQ(pthread_setattr_default_np(&attributes), 0);

	// WHEN: a script needs one
	const Result result = run("echo a | cat; echo no");
	pthread_setattr_default_np(&former_attributes);

	// THEN: it ends there
	EXPECT_EQ(result.error, file("script0") + ":1: cannot start a thread\n");
	EXPECT_EQ(result.status, 2);
	EXPECT_EQ(result.output, "");
#endif
}

TEST_F(ShellTest, AScriptRunsWithoutAWorkingDirectory)
{
	// GIVEN: a process whose working directory has been deleted
	const int former = open(".", O_RDONLY);
	ASSERT_EQ(mkdir(file("directory").c_str(), 0777), 0);
	ASSERT_EQ(chdir(file("directory").c_str()), 0);
	ASSERT_EQ(rmdir(file("directory").c_str()), 0);

	// WHEN: a script runs that does not need it
	const Result result = run("echo a; cd /; pwd");
	ASSERT_EQ(fchdir(former), 0);
	close(former);

	// THEN: it works
	EXPECT_EQ(result.output, "a\n/\n");
	EXPECT_EQ(result.status, 0);
}

#endif
