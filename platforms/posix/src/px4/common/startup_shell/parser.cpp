/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file parser.cpp
 */

#include "parser.h"

#include <algorithm>

namespace px4_shell
{

namespace
{

bool is_one_of(const Token &token, std::initializer_list<const char *> texts)
{
	return std::any_of(texts.begin(), texts.end(), [&](const char *text) { return token.is(text); });
}

/** Whether a list ends in front of this token, because it cannot start a command. */
bool ends_list(const Token &token)
{
	return token.type == Token::Type::End
	       || is_one_of(token, {")", ";;", ";&", "then", "elif", "else", "fi", "do", "done", "esac", "}", "in"});
}

/** A list, AND-OR list or pipeline of one command is that command. */
CommandPointer simplify(const std::shared_ptr<Command> &command)
{
	return command->commands.size() == 1 ? command->commands[0] : command;
}

} // namespace

CommandPointer Parser::next_command()
{
	do {
		advance();
	} while (_token.type == Token::Type::Newline);

	if (_token.type == Token::Type::End) { return nullptr; }

	const CommandPointer command = simplify(list(true));
	expect(_token.type == Token::Type::Newline || _token.type == Token::Type::End);
	return problem() ? nullptr : command;
}

CommandPointer Parser::read_commands(bool parenthesized)
{
	Token token = std::exchange(_token, Token());
	std::vector<Document> documents = std::exchange(_documents, {});

	advance();
	const NewCommand commands = list(false);
	expect(parenthesized ? _token.is(")") : _token.type == Token::Type::End);

	if (!_documents.empty()) { fail("a here-document that starts after its command substitution", true); }

	_documents = std::move(documents);
	_token = std::move(token);
	return commands->commands.empty() ? nullptr : simplify(commands);
}

void Parser::skip_newlines()
{
	while (_token.type == Token::Type::Newline) { advance(); }
}

/** Reads the value of an alias in the place of its name, where the grammar expects a command (XCU 2.3.1). */
void Parser::replace_aliases()
{
	while (_token.type == Token::Type::Text) {
		const auto alias = _aliases.find(_token.text);

		if (alias == _aliases.end() || ends_list(_token)
		    || is_one_of(_token, {"!", "{", "if", "while", "until", "for", "case"})
		    || std::count(_token.aliases.begin(), _token.aliases.end(), alias->first) > 0) { return; }

		insert_alias(_token, alias->second);
		advance();
	}
}

/** Goes to the next token if this is the one. */
bool Parser::accept(const char *text)
{
	const bool found = _token.is(text);

	if (found) { advance(); }

	return found;
}

void Parser::expect(bool found)
{
	if (!found) { unexpected(); }
}

void Parser::unexpected()
{
	static const char *const types[] {"end of file", "newline", "operator ", "number ", "word "};
	fail(std::string("syntax error: unexpected ") + types[static_cast<int>(_token.type)] + _token.text, false, _token.line);
}

Parser::NewCommand Parser::start(Command::Type type) const
{
	NewCommand command = std::make_shared<Command>();
	command->type = type;
	command->line = _token.line;
	return command;
}

/** list and term: AND-OR lists with separators between them. */
Parser::NewCommand Parser::list(bool one_line)
{
	const NewCommand result = start(Command::Type::List);

	for (bool separated = true; separated;) {
		replace_aliases();

		if (_token.type == Token::Type::Newline && !one_line) {
			advance();
			continue;
		}

		if (_token.type == Token::Type::Newline || ends_list(_token)) { break; }

		CommandPointer command = and_or();

		if (_token.is("&")) {
			const NewCommand background = start(Command::Type::Background);
			background->commands.push_back(std::move(command));
			command = background;
		}

		result->commands.push_back(std::move(command));
		separated = accept("&") || accept(";") || (_token.type == Token::Type::Newline && !one_line);
	}

	return result;
}

CommandPointer Parser::compound_list()
{
	const NewCommand commands = list(false);
	expect(!commands->commands.empty());
	return simplify(commands);
}

CommandPointer Parser::and_or()
{
	const NewCommand result = start(Command::Type::AndOr);
	result->commands.push_back(pipeline());

	while (_token.is("&&") || _token.is("||")) {
		result->operators += _token.text[0];
		advance();
		skip_newlines();
		result->commands.push_back(pipeline());
	}

	return simplify(result);
}

CommandPointer Parser::pipeline()
{
	replace_aliases();

	if (!_token.is("!")) { return pipe_sequence(); }

	const NewCommand result = start(Command::Type::Not);
	advance();
	result->commands.push_back(pipe_sequence());
	return result;
}

CommandPointer Parser::pipe_sequence()
{
	const NewCommand result = start(Command::Type::Pipeline);
	result->commands.push_back(command());

	while (accept("|")) {
		skip_newlines();
		result->commands.push_back(command());
	}

	return simplify(result);
}

CommandPointer Parser::command()
{
	const Nesting nesting(_depth);
	limit_depth();
	replace_aliases();

	if (ends_list(_token) || _token.is("!")) {
		unexpected();
		return nullptr;
	}

	NewCommand result = compound_command();

	if (!result) { return simple_command(); }

	while (io_redirect(*result)) {}

	return result;
}

/** @return null if the next token does not start a compound command */
Parser::NewCommand Parser::compound_command()
{
	if (_token.is("(") || _token.is("{")) {
		const NewCommand result = start(_token.is("(") ? Command::Type::Subshell : Command::Type::List);
		const char *const end = _token.is("(") ? ")" : "}";
		advance();
		result->commands.push_back(compound_list());
		expect(accept(end));
		return result;
	}

	if (_token.is("if")) { return if_clause(); }

	if (_token.is("while")) { return while_clause(Command::Type::While); }

	if (_token.is("until")) { return while_clause(Command::Type::Until); }

	if (_token.is("for")) { return for_clause(); }

	if (_token.is("case")) { return case_clause(); }

	return nullptr;
}

Parser::NewCommand Parser::if_clause()
{
	const NewCommand result = start(Command::Type::If);

	do {
		advance(); // if or elif
		result->commands.push_back(compound_list());
		expect(accept("then"));
		result->commands.push_back(compound_list());
	} while (_token.is("elif"));

	if (accept("else")) { result->commands.push_back(compound_list()); }

	expect(accept("fi"));
	return result;
}

Parser::NewCommand Parser::while_clause(Command::Type type)
{
	const NewCommand result = start(type);
	advance();
	result->commands.push_back(compound_list());
	result->commands.push_back(do_group());
	return result;
}

Parser::NewCommand Parser::for_clause()
{
	const NewCommand result = start(Command::Type::For);
	advance();
	expect(is_name(_token.text));
	result->name = _token.text;
	advance();
	skip_newlines();

	if (accept("in")) {
		for (; _token.type == Token::Type::Text; advance()) { result->words.push_back(std::move(_token.word)); }

		expect(accept(";") || _token.type == Token::Type::Newline);

	} else {
		Part parameters;
		parameters.type = Part::Type::Parameter;
		parameters.quoted = true;
		parameters.text = "@";
		result->words.push_back({parameters});
		accept(";");
	}

	skip_newlines();
	result->commands.push_back(do_group());
	return result;
}

Parser::NewCommand Parser::case_clause()
{
	const NewCommand result = start(Command::Type::Case);
	advance();
	expect(_token.type == Token::Type::Text);
	result->words.push_back(std::move(_token.word));
	advance();
	skip_newlines();
	expect(accept("in"));
	skip_newlines();

	while (!accept("esac") && !problem()) { result->items.push_back(case_item()); }

	return result;
}

CaseItem Parser::case_item()
{
	CaseItem result;
	accept("("); // makes esac a pattern

	do {
		expect(_token.type == Token::Type::Text);
		result.patterns.push_back(std::move(_token.word));
		advance();
	} while (accept("|"));

	expect(accept(")"));
	const NewCommand commands = list(false);

	if (!commands->commands.empty()) { result.commands = simplify(commands); }

	result.falls_through = accept(";&");
	expect(result.falls_through || accept(";;") || _token.is("esac"));
	skip_newlines();
	return result;
}

CommandPointer Parser::do_group()
{
	expect(accept("do"));
	const CommandPointer result = compound_list();
	expect(accept("done"));
	return result;
}

Parser::NewCommand Parser::simple_command()
{
	NewCommand result = start(Command::Type::Simple);
	bool empty = true;

	for (;; empty = false) {
		if (io_redirect(*result)) { continue; }

		if (result->words.empty() || _token.after_alias) { replace_aliases(); }

		if (_token.type != Token::Type::Text) { break; }

		Assignment assignment;
		const std::string name = _token.text;

		if (result->words.empty() && split_assignment(_token.word, assignment.name)) {
			assignment.value = std::move(_token.word);
			result->assignments.push_back(std::move(assignment));
			advance();
			continue;
		}

		result->words.push_back(std::move(_token.word));
		advance();

		if (empty && _token.is("(")) { return function_definition(name); }
	}

	expect(!empty);
	return result;
}

Parser::NewCommand Parser::function_definition(const std::string &name)
{
	const NewCommand result = start(Command::Type::Function);
	result->name = name;
	expect(is_name(name));
	advance(); // (
	expect(accept(")"));
	skip_newlines();
	replace_aliases();
	const NewCommand body = compound_command();
	expect(body != nullptr);

	while (body && io_redirect(*body)) {}

	result->commands.push_back(body);
	return result;
}

/** @return false if the next token does not start a redirection */
bool Parser::io_redirect(Command &command)
{
	Redirection result;
	result.descriptor = -1;

	if (_token.type == Token::Type::Number) {
		if (_token.text.size() > 1) { fail("file descriptor " + _token.text, true); }

		result.descriptor = _token.text[0] - '0';
		advance();
	}

	if (_token.type != Token::Type::Operator || (_token.text[0] != '<' && _token.text[0] != '>')) { return false; }

	if (result.descriptor < 0) { result.descriptor = _token.text[0] == '<' ? 0 : 1; }

	result.operation = _token.text;
	result.target = std::make_shared<Word>();

	if (result.operation.compare(0, 2, "<<") == 0) {
		Document document{result.target, "", false, result.operation == "<<-"};
		_token = read_token(true);

		for (const Part &part : _token.word) {
			document.delimiter += part.text;
			document.quoted = document.quoted || part.quoted;
		}

		_documents.push_back(std::move(document));
		result.operation = "<<";

	} else {
		advance();
		*result.target = std::move(_token.word);
	}

	expect(_token.type == Token::Type::Text);
	advance();
	command.redirections.push_back(std::move(result));
	return true;
}

} // namespace px4_shell
