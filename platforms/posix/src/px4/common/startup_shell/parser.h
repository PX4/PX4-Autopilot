/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file parser.h
 *
 * Makes the syntax tree of a script from its tokens, after the grammar in XCU 2.10.2.
 */

#pragma once

#include "lexer.h"

#include <map>
#include <utility>

namespace px4_shell
{

using Aliases = std::map<std::string, std::string>;

class Parser : public Lexer
{
public:
	/** @param line  the number of the first line, for messages */
	Parser(std::string text, const Aliases &aliases, int line = 1) : Lexer(std::move(text), line), _aliases(aliases) {}

	/**
	 * Reads the next complete command, which has to run before the one after it is read: it can change the aliases.
	 *
	 * @return null at the end of the text and after a problem
	 */
	CommandPointer next_command();

	using Lexer::read_document;

private:
	using NewCommand = std::shared_ptr<Command>;

	CommandPointer read_commands(bool parenthesized) override;

	void advance() { _token = read_token(); }
	void skip_newlines();
	void replace_aliases();
	bool accept(const char *text);
	void expect(bool found);
	void unexpected();
	NewCommand start(Command::Type type) const;

	// The productions of the grammar, except those that are only a list of alternatives or a repetition
	NewCommand list(bool one_line);
	CommandPointer compound_list();
	CommandPointer and_or();
	CommandPointer pipeline();
	CommandPointer pipe_sequence();
	CommandPointer command();
	NewCommand compound_command();
	NewCommand if_clause();
	NewCommand while_clause(Command::Type type);
	NewCommand for_clause();
	NewCommand case_clause();
	CaseItem case_item();
	CommandPointer do_group();
	NewCommand simple_command();
	NewCommand function_definition(const std::string &name);
	bool io_redirect(Command &command);

	const Aliases &_aliases;
	Token _token; ///< the next one that no production has used yet
};

} // namespace px4_shell
