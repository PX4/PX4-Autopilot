/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <conversion.hpp>
#include <px4_sitl/px4_sitl.hpp>

#include <gtest/gtest.h>

#include <array>
#include <fstream>
#include <iterator>
#include <regex>

using namespace px4_sitl;

namespace
{

Layout layout_of(const std::string &description)
{
	Layout layout;
	EXPECT_TRUE(layout.read(description)) << description;
	return layout;
}

/** @return what is in the way of a message */
std::vector<std::string> problems_with(const std::string &program, const std::string &px4, bool to_px4)
{
	std::vector<std::string> problems;
	Conversion{layout_of(program), layout_of(px4), to_px4, problems};
	return problems;
}

/** A program reads what PX4 has written. @return what the program has then */
template<typename Program, typename Px4>
Program read(const std::string &program_fields, Program program, const std::string &px4_fields, const Px4 &px4)
{
	std::vector<std::string> problems;
	const Conversion conversion{layout_of(program_fields), layout_of(px4_fields), false, problems};
	EXPECT_EQ(problems, std::vector<std::string> {});
	conversion.run(reinterpret_cast<const uint8_t *>(&px4), reinterpret_cast<uint8_t *>(&program));
	return program;
}

} // namespace

TEST(LayoutTest, FindsFieldsBehindArraysAndPadding)
{
	// GIVEN: a description with an array, and with padding in the middle and at the end
	const std::string description =
		"uint64_t timestamp;float[3] xyz;bool valid;uint8_t[7] _padding0;double height;char name;uint8_t[7] _padding1;";

	// WHEN: it is read
	const Layout layout = layout_of(description);

	// THEN: the fields are where a compiler puts them, and the padding is none of them
	ASSERT_EQ(layout.fields.size(), 5u);
	EXPECT_EQ(layout.fields[1].name, "xyz");
	EXPECT_EQ(layout.fields[1].count, 3u);
	EXPECT_EQ(layout.fields[2].offset, 20u);
	EXPECT_EQ(layout.fields[3].offset, 28u);
	EXPECT_EQ(layout.size, 44u);
	EXPECT_EQ(layout.padding, 7u);
}

TEST(LayoutTest, RefusesWhatIsNoDescription)
{
	for (const char *description : {
		     " ", " float x;", "float", "float x", "floatx;", "float;x y;", "float[0] x;", "float[-1] x;", "float[3 x;", "float[] x;",
		     "float[3]x y;", "float[3x] y;", "esc_report[8] esc;", "float[99999999999999999999] x;", "uint8_t[65533] x;uint8_t y;"
	     }) {
		// GIVEN: a text with a mistake
		Layout layout;

		// WHEN: it is read
		const bool is_read = layout.read(description);

		// THEN: that fails
		EXPECT_FALSE(is_read) << description;
	}
}

TEST(LayoutTest, KnowsWhereACompilerPutsAField)
{
	// GIVEN: a struct with a bool before a float. The compiler adds three bytes in between
	struct Struct {
		uint64_t timestamp;
		bool fix;
		float heading;
	};

	// WHEN: the text puts these bytes at the end
	constexpr char WRONG[] = "uint64_t timestamp;bool fix;float heading;uint8_t[3] _padding0;";
	constexpr char RIGHT[] = "uint64_t timestamp;bool fix;uint8_t[3] _padding0;float heading;";

	// THEN: the size is the same, and both the check at compile time and that of start() notice it all the same
	EXPECT_EQ(layout_of(WRONG).size, sizeof(Struct));
	EXPECT_FALSE(layout_of(WRONG).is_natural());
	EXPECT_TRUE(layout_of(RIGHT).is_natural());
	static_assert(detail::size_of(WRONG) == 0);
	static_assert(detail::size_of(RIGHT) == sizeof(Struct));
}

TEST(LayoutTest, AgreesWithTheCheckAtCompileTime)
{
	// GIVEN: descriptions of which each has one mistake
	// WHEN: the compiler looks at them
	// THEN: it finds the mistakes that start() finds
	static_assert(detail::size_of("uint64_t timestamp;float[3] xyz;bool a;char b;int16_t c;") == 24);
	static_assert(detail::size_of("float") == 0);
	static_assert(detail::size_of("float x") == 0);
	static_assert(detail::size_of("floatx;") == 0);
	static_assert(detail::size_of("float[3 x;") == 0);
	static_assert(detail::size_of("float[3]x y;") == 0);
	static_assert(detail::size_of("float[3x] y;") == 0);
	static_assert(detail::size_of("esc_report[8] esc;") == 0);
}

TEST(ConversionTest, CopiesFieldsByName)
{
	// GIVEN: a struct of the program and one of PX4 with other places, and a field that only PX4 has
	struct Program {
		float x, y;
	} const program{1.f, 2.f};
	struct Px4 {
		uint32_t id;
		float y, x;
	} px4{7, 0.f, 0.f};
	std::vector<std::string> problems;
	const Conversion conversion{layout_of("float x;float y;"), layout_of("uint32_t id;float y;float x;"), true, problems};

	// WHEN: the program writes
	conversion.run(reinterpret_cast<const uint8_t *>(&program), reinterpret_cast<uint8_t *>(&px4));

	// THEN: each number arrives in the field with its name, and the other field stays as it is
	EXPECT_TRUE(problems.empty());
	EXPECT_EQ(px4.x, 1.f);
	EXPECT_EQ(px4.y, 2.f);
	EXPECT_EQ(px4.id, 7u);
}

TEST(ConversionTest, KeepsNumbersThatBecomeWider)
{
	// GIVEN: numbers at the edges of their types in PX4
	// WHEN: a program with wider types reads them
	// THEN: they are the same numbers
	EXPECT_EQ((read<int64_t, int8_t>("int64_t x;", 0, "int8_t x;", -128)), -128);
	EXPECT_EQ((read<int32_t, int16_t>("int32_t x;", 0, "int16_t x;", 32767)), 32767);
	EXPECT_EQ((read<int32_t, uint16_t>("int32_t x;", 0, "uint16_t x;", 65535)), 65535);
	EXPECT_EQ((read<uint64_t, uint32_t>("uint64_t x;", 0, "uint32_t x;", 4294967295u)), 4294967295u);
	EXPECT_EQ((read<double, float>("double x;", 0., "float x;", .1f)), static_cast<double>(.1f));

	// THEN: each one of an array, too
	EXPECT_EQ((read<std::array<double, 3>, std::array<float, 3>>("double[3] x;", {}, "float[3] x;", {1.f, 2.f, 3.f})), (std::array<double, 3> {1., 2., 3.}));
}

TEST(ConversionTest, RefusesNumbersThatDoNotFit)
{
	// GIVEN: a type, and one that does not hold each of its numbers
	const std::vector<std::pair<std::string, std::string>> pairs{{"double", "float"}, {"int32_t", "int16_t"}, {"int16_t", "uint16_t"},
		{"uint16_t", "int16_t"}, {"bool", "uint8_t"}, {"uint8_t", "bool"}, {"int32_t", "float"}, {"int32_t", "double"}, {"char", "uint8_t"}};

	for (const auto &[from, to] : pairs) {
		// WHEN: a program reads such a field, or writes it
		const auto when_read = problems_with(to + " x;", from + " x;", false), when_written = problems_with(from + " x;", to + " x;", true);

		// THEN: it learns the name of the field and both types
		EXPECT_EQ(when_read, std::vector<std::string> {"x as " + from + " and not as " + to});
		EXPECT_EQ(when_written, std::vector<std::string> {"x as " + to + " and not as " + from});
	}
}

TEST(ConversionTest, NamesEachFieldThatIsMissing)
{
	// GIVEN: a program that uses two fields that PX4 does not have
	const std::string program = "float lat;float x;float lon;", px4 = "double latitude;float x;";

	// WHEN: the two structs meet
	const auto problems = problems_with(program, px4, false);

	// THEN: it learns both names
	EXPECT_EQ(problems, (std::vector<std::string> {"no field lat", "no field lon"}));
}

TEST(ConversionTest, FillsAnArrayThatIsShorterInTheProgram)
{
	// GIVEN: PX4 with four outputs
	using Four = std::array<float, 4>;
	const Four outputs{1.f, 2.f, 3.f, 4.f};

	// WHEN: a program reads the first two of them, and another one writes two
	const auto two = read<std::array<float, 2>, Four>("float[2] x;", {}, "float[4] x;", outputs);
	std::vector<std::string> problems;
	Four written{};
	const Conversion conversion{layout_of("float[2] x;"), layout_of("float[4] x;"), true, problems};
	conversion.run(reinterpret_cast<const uint8_t *>(&outputs), reinterpret_cast<uint8_t *>(&written));

	// THEN: each has these two, and nothing behind them
	EXPECT_EQ(two, (std::array<float, 2> {1.f, 2.f}));
	EXPECT_EQ(written, (Four{1.f, 2.f, 0.f, 0.f}));
}

TEST(ConversionTest, RefusesAnArrayThatIsLongerInTheProgram)
{
	// GIVEN: a program that wants six numbers from PX4 or has six for it, where PX4 has four
	// WHEN: the two structs meet
	// THEN: it learns that. What is missing would be 0, or be lost
	EXPECT_EQ(problems_with("float[6] x;", "float[4] x;", false), std::vector<std::string> {"x[4] and not x[6]"});
	EXPECT_EQ(problems_with("float[6] x;", "float x;", true), std::vector<std::string> {"x[1] and not x[6]"});

	// THEN: only a text can have more room than it needs
	EXPECT_EQ(problems_with("char[6] x;", "char[4] x;", false), std::vector<std::string> {});
}

TEST(ConversionTest, EndsATextThatIsCutOff)
{
	// GIVEN: a text of PX4 that is longer than the room in the program
	struct Text {
		char text[9];
	} const px4{"Takeoff!"};
	struct ShortText {
		char text[5];
	};

	// WHEN: the program reads it
	const auto program = read<ShortText, Text>("char[5] text;", {}, "char[9] text;", px4);

	// THEN: it can be printed
	EXPECT_STREQ(program.text, "Take");
}

TEST(MessagesTest, HaveTheirFieldsInTheOrderOfTheirDescriptions)
{
	// GIVEN: messages.hpp without comments and default values. The compiler checks the size of a struct, but not that x comes before y
	std::ifstream file{MESSAGES};
	std::string text{std::istreambuf_iterator<char>{file}, {}};
	text = std::regex_replace(text, std::regex{R"(//[^\n]*|\{[^{}\n]*\})"}, "");
	const std::regex name{R"((\w+)(\[\d+\])?\s*[,;])"};
	const auto names_in = [&](const std::string & declarations) {
		std::vector<std::string> names;

		for (std::sregex_iterator match{declarations.begin(), declarations.end(), name}, end; match != end; ++match) { names.push_back((*match)[1]); }

		return names;
	};
	int structs = 0;

	for (std::size_t begin = 0; (begin = text.find("\nstruct ", begin)) != std::string::npos; begin++) {
		// WHEN: somebody compares the fields of a struct with its description
		const std::size_t members = text.find('{', begin), constants = text.find("static constexpr", begin), description = text.find("fields[] =",
					    begin);
		const std::string title = text.substr(begin + 8, members - begin - 9);

		// THEN: they have the same names in the same order
		EXPECT_EQ(names_in(text.substr(members, constants - members)), names_in(text.substr(description, text.find("\n};",
				description) - description))) << title;
		structs++;
	}

	EXPECT_GT(structs, 20);
}
