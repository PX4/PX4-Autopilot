/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file arithmetic.cpp
 */

#include "expansion.h"

#include <cerrno>
#include <cstdlib>
#include <cstring>

namespace px4_shell
{

namespace
{

constexpr int MAX_DEPTH{100}; // of parentheses and signs

// Overflow wraps around, and only the lower 6 bits of a shift count, which is what processors do
uint64_t bits(int64_t value) { return static_cast<uint64_t>(value); }
int64_t number(uint64_t value) { return static_cast<int64_t>(value); }

struct Operator {
	const char *text;
	int precedence;         ///< 0 for assignments
	int64_t (*calculate)(int64_t a, int64_t b);
};

// Those with more characters come first
const Operator operators[] {
	{"<<=", 0, nullptr},
	{">>=", 0, nullptr},
	{"||", 1, [](int64_t a, int64_t b) { return int64_t(a || b); }},
	{"&&", 2, [](int64_t a, int64_t b) { return int64_t(a && b); }},
	{"==", 6, [](int64_t a, int64_t b) { return int64_t(a == b); }},
	{"!=", 6, [](int64_t a, int64_t b) { return int64_t(a != b); }},
	{"<=", 7, [](int64_t a, int64_t b) { return int64_t(a <= b); }},
	{">=", 7, [](int64_t a, int64_t b) { return int64_t(a >= b); }},
	{"<<", 8, [](int64_t a, int64_t b) { return number(bits(a) << (b & 63)); }},
	{">>", 8, [](int64_t a, int64_t b) { return a >> (b & 63); }},
	{"*=", 0, nullptr},
	{"/=", 0, nullptr},
	{"%=", 0, nullptr},
	{"+=", 0, nullptr},
	{"-=", 0, nullptr},
	{"&=", 0, nullptr},
	{"^=", 0, nullptr},
	{"|=", 0, nullptr},
	{"=", 0, nullptr},
	{"|", 3, [](int64_t a, int64_t b) { return a | b; }},
	{"^", 4, [](int64_t a, int64_t b) { return a ^ b; }},
	{"&", 5, [](int64_t a, int64_t b) { return a & b; }},
	{"<", 7, [](int64_t a, int64_t b) { return int64_t(a < b); }},
	{">", 7, [](int64_t a, int64_t b) { return int64_t(a > b); }},
	{"+", 9, [](int64_t a, int64_t b) { return number(bits(a) + bits(b)); }},
	{"-", 9, [](int64_t a, int64_t b) { return number(bits(a) - bits(b)); }},
	{"*", 10, [](int64_t a, int64_t b) { return number(bits(a) * bits(b)); }},
	{"/", 10, [](int64_t a, int64_t b) { return b == -1 ? number(0 - bits(a)) : a / b; }},
	{"%", 10, [](int64_t a, int64_t b) { return b == -1 ? 0 : a % b; }},
};

/** The operator that a text starts with, null if there is none. */
const Operator *find_operator(const char *text)
{
	for (const Operator &operation : operators) {
		if (strncmp(text, operation.text, strlen(operation.text)) == 0) { return &operation; }
	}

	return nullptr;
}

class Calculator
{
public:
	Calculator(Interpreter &shell, const std::string &expression) : _shell(shell), _expression(expression) {}

	bool calculate(int64_t &result)
	{
		result = assignment();

		if (*rest() != '\0') { fail("unexpected operand or operator"); }

		return !_failed;
	}

private:
	const char *rest();
	bool accept(char c);
	void fail(const std::string &message);
	std::string read_name();
	int64_t variable(const std::string &name);
	int64_t apply(const Operator &operation, int64_t a, int64_t b);

	int64_t assignment();
	int64_t conditional();
	int64_t binary(int precedence);
	int64_t unary();

	Interpreter &_shell;
	const std::string &_expression;
	size_t _position{0};
	int _depth{0};
	int _skipped{0};        ///< greater than 0 in a part that has no effect, like the one after 0 &&
	bool _failed{false};
};

/** What follows, after white space. */
const char *Calculator::rest()
{
	_position = std::min(_expression.find_first_not_of(" \t\n", _position), _expression.size());
	return _expression.c_str() + _position;
}

bool Calculator::accept(char c)
{
	const bool found = *rest() == c;
	_position += found;
	return found;
}

void Calculator::fail(const std::string &message)
{
	if (!_failed) { _shell.fatal("arithmetic expression: " + message + ": \"" + _expression + "\""); }

	_failed = true;
	_position = _expression.size();
}

std::string Calculator::read_name()
{
	std::string name;

	for (const char *c = rest(); is_name(name + *c); ++c) { name += *c; }

	_position += name.size();
	return name;
}

int64_t Calculator::variable(const std::string &name)
{
	std::string text;
	int64_t value = 0;

	if (_skipped == 0 && _shell.get(name, text) && text.find_first_not_of(" \t\n") != std::string::npos
	    && !parse_integer(text, 0, value)) { fail(name + " is not a number"); }

	return value;
}

int64_t Calculator::apply(const Operator &operation, int64_t a, int64_t b)
{
	if (_skipped > 0 || _failed) { return 0; }

	if (b == 0 && (*operation.text == '/' || *operation.text == '%')) {
		fail("division by zero");
		return 0;
	}

	return operation.calculate(a, b);
}

int64_t Calculator::assignment()
{
	rest();
	const size_t start = _position;
	const std::string name = read_name();
	const Operator *const operation = find_operator(rest());

	if (name.empty() || operation == nullptr || operation->precedence != 0) {
		_position = start;
		return conditional();
	}

	_position += strlen(operation->text);
	int64_t value = assignment();
	const std::string calculation(operation->text, strlen(operation->text) - 1); // += adds first

	if (!calculation.empty()) { value = apply(*find_operator(calculation.c_str()), variable(name), value); }

	if (_skipped == 0 && !_failed) { _shell.assign(name, std::to_string(value)); }

	return value;
}

int64_t Calculator::conditional()
{
	const int64_t condition = binary(1);

	if (!accept('?')) { return condition; }

	_skipped += condition == 0;
	const int64_t value = assignment();
	_skipped -= condition == 0;

	if (!accept(':')) { fail("missing :"); }

	_skipped += condition != 0;
	const int64_t otherwise = conditional();
	_skipped -= condition != 0;

	return condition != 0 ? value : otherwise;
}

/** Operators with at least this precedence. All of them associate from left to right. */
int64_t Calculator::binary(int precedence)
{
	int64_t left = unary();

	for (;;) {
		const Operator *const operation = find_operator(rest());

		if (operation == nullptr || operation->precedence < precedence) { return left; }

		_position += strlen(operation->text);
		const bool decided = (operation->precedence == 1 && left != 0) || (operation->precedence == 2 && left == 0);
		_skipped += decided;
		const int64_t right = binary(operation->precedence + 1);
		_skipped -= decided;
		left = apply(*operation, left, right);
	}
}

int64_t Calculator::unary()
{
	const Nesting nesting(_depth);

	if (_depth > MAX_DEPTH) { fail("too many parentheses"); }

	if (accept('+')) { return unary(); }

	if (accept('-')) { return number(0 - bits(unary())); }

	if (accept('!')) { return unary() == 0; }

	if (accept('~')) { return ~unary(); }

	if (accept('(')) {
		const int64_t value = assignment();

		if (!accept(')')) { fail("missing )"); }

		return value;
	}

	const std::string name = read_name();

	if (!name.empty()) { return variable(name); }

	const char *const start = rest();
	char *end = nullptr;
	const int64_t value = strtoll(start, &end, 0);
	_position += size_t(end - start);

	if (end == start) { fail("missing operand"); }

	return value;
}

} // namespace

bool calculate(Interpreter &shell, const std::string &expression, int64_t &result)
{
	return Calculator(shell, expression).calculate(result);
}

bool parse_integer(const std::string &text, int base, int64_t &value)
{
	char *end = nullptr;
	errno = 0;
	value = strtoll(text.c_str(), &end, base);
	return errno == 0 && end != text.c_str() && text.find_first_not_of(" \t\n", size_t(end - text.c_str())) == std::string::npos;
}

} // namespace px4_shell
