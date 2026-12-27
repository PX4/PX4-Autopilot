/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file lexer.h
 *
 * Cuts the text of a script into tokens, and words into parts (XCU 2.2, 2.3, 2.6, 2.7.4).
 */

#pragma once

#include "syntax.h"

namespace px4_shell
{

struct Token {
	enum class Type {
		End,
		Newline,
		Operator,
		Number, ///< in front of < or >: the descriptor to redirect
		Text,   ///< any other word
	};

	/** Whether this is an operator or an unquoted word, such as a reserved word. */
	bool is(const char *expected) const { return (type == Type::Operator || type == Type::Text) && text == expected; }

	Type type{Type::End};
	std::string text;                 ///< empty for a word in which something is quoted or expanded
	Word word;
	int line{0};
	std::vector<std::string> aliases; ///< the aliases whose values it comes from: they do not apply to it again
	bool after_alias{false};          ///< follows an alias whose value ends with a blank: an alias applies to it too
};

/** Why a script cannot be read. */
struct Problem {
	int line;
	std::string message;
	bool unsupported; ///< the script may be correct, but this shell cannot run it
};

class Lexer
{
public:
	explicit Lexer(std::string text, int line = 1);
	virtual ~Lexer() = default;

	/** The first problem that was found, null if there is none. After it, the text is at its end. */
	const Problem *problem() const { return _problem.get(); }

protected:
	/** Reads commands: up to the closing parenthesis of $( ), or to the end of the text of ` `. */
	virtual CommandPointer read_commands(bool parenthesized) = 0;

	/** Reads the next token. The delimiter of a here-document is a word in which $ and ` stand for themselves. */
	Token read_token(bool delimiter = false);

	/** Reads the value of an alias next, in the place of a token. */
	void insert_alias(const Token &token, const std::string &value);

	/** Reads the rest of the text as if it was in double quotes. */
	Word read_document();

	/** Ends the text with a problem. `at_line` is 0 for the current line. */
	void fail(const std::string &message, bool unsupported = false, int at_line = 0);

	/** To call at each level of the script that contains another one. */
	void limit_depth();

	/** A here-document whose text follows after the next newline. */
	struct Document {
		std::shared_ptr<Word> target;
		std::string delimiter;
		bool quoted;     ///< nothing in the text is expanded
		bool strip_tabs;
	};

	std::vector<Document> _documents;
	int _depth{0};

private:
	static constexpr int END_OF_TEXT{-1};
	static constexpr int END_OF_WORD{-2};

	/** The script, the value of an alias, the text of ` ` or of a here-document. The last one is read first. */
	struct Source {
		std::string text;
		int line;
		std::vector<std::string> aliases;       ///< reading goes on in the source below after the value of an alias
		size_t position{0};
	};

	int peek(bool raw = false);
	int next(bool raw = false);
	int line() const;

	void read_documents();
	void read_text(Word &word, int end, const char *escapes);
	void read_dollar(Word &word, bool quoted);
	void read_braces(Part &part);
	void read_backquotes(Word &word, bool quoted);

	std::vector<Source> _sources;
	bool _after_alias{false};
	bool _delimiter{false};
	std::unique_ptr<Problem> _problem;
};

} // namespace px4_shell
