/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file pwd.cpp
 *
 * Users and groups, see <pwd.h> for how their numbers come from Windows.
 */

#include "path.h"

#include <px4_posix/files.h>

#include <grp.h>
#include <pwd.h>
#include <string.h>

#include <vector>

#include <sddl.h>

namespace px4_posix
{

namespace
{

/** A SID of an account or group. Empty if there is none. */
class Sid
{
public:
	Sid() = default;
	explicit Sid(PSID sid) : _bytes(static_cast<char *>(sid), static_cast<char *>(sid) + GetLengthSid(sid)) {}

	explicit operator bool() const { return !_bytes.empty(); }
	PSID get() const { return const_cast<char *>(_bytes.data()); }

	/** The number that POSIX programs see. */
	DWORD id() const { return *GetSidSubAuthority(get(), *GetSidSubAuthorityCount(get()) - 1u); }

	/** The account of the same domain with another number. */
	Sid neighbour(DWORD number) const
	{
		Sid other = *this;
		*GetSidSubAuthority(other.get(), *GetSidSubAuthorityCount(other.get()) - 1u) = number;
		return other;
	}

private:
	std::vector<char> _bytes;
};

/** What Windows knows about the user of this process. */
template<typename Information>
const Information &token_information(TOKEN_INFORMATION_CLASS kind)
{
	static const std::vector<char> bytes = [kind] {
		std::vector<char> buffer;
		HANDLE token;
		DWORD size = 0;

		if (OpenProcessToken(GetCurrentProcess(), TOKEN_QUERY, &token))
		{
			GetTokenInformation(token, kind, nullptr, 0, &size);
			buffer.resize(size);
			GetTokenInformation(token, kind, buffer.data(), size, &size);
			CloseHandle(token);
		}

		return buffer;
	}();
	return *reinterpret_cast<const Information *>(bytes.data());
}

const Sid &own_user()
{
	static const Sid sid(token_information<TOKEN_USER>(TokenUser).User.Sid);
	return sid;
}

const Sid &own_group()
{
	static const Sid sid(token_information<TOKEN_PRIMARY_GROUP>(TokenPrimaryGroup).PrimaryGroup);
	return sid;
}

bool matches_kind(PSID sid, SID_NAME_USE use, bool wants_group)
{
	// Windows can give a process its user's SID as its primary group.
	if (wants_group && use == SidTypeUser) {
		return EqualSid(sid, own_group().get());
	}

	const bool is_group = use == SidTypeGroup || use == SidTypeAlias || use == SidTypeWellKnownGroup;
	return is_group == wants_group;
}

/** The name of an account, or an empty one if there is no account of this kind. */
std::string name_of(const Sid &sid, bool wants_group)
{
	wchar_t name[256];
	wchar_t domain[256];
	DWORD name_size = 256;
	DWORD domain_size = 256;
	SID_NAME_USE use;

	if (!LookupAccountSidW(nullptr, sid.get(), name, &name_size, domain, &domain_size, &use) || !matches_kind(sid.get(), use, wants_group)) {
		return {};
	}

	return to_utf8(name, name_size);
}

Sid find_by_name(const char *name, bool wants_group)
{
	std::wstring wide;
	char sid[SECURITY_MAX_SID_SIZE];
	wchar_t domain[256];
	DWORD sid_size = sizeof(sid);
	DWORD domain_size = 256;
	SID_NAME_USE use;
	const Sid &own = wants_group ? own_group() : own_user();

	if (_stricmp(name_of(own, wants_group).c_str(), name) == 0) {
		return own; // Wine does not find the group of a local user by its name, "None"
	}

	if (!to_wide(name, wide) || wide.empty()
	    || !LookupAccountNameW(nullptr, wide.c_str(), sid, &sid_size, domain, &domain_size, &use) || !matches_kind(sid, use, wants_group)) {
		return Sid();
	}

	return Sid(sid);
}

/** The directory with the files of a user, empty for an account that never logged on. */
std::string home_of(const Sid &sid)
{
	wchar_t *text;
	wchar_t directory[MAX_PATH] {};
	DWORD size = sizeof(directory);

	if (ConvertSidToStringSidW(sid.get(), &text)) {
		const std::wstring key = std::wstring(L"SOFTWARE\\Microsoft\\Windows NT\\CurrentVersion\\ProfileList\\") + text;
		LocalFree(text);
		RegGetValueW(HKEY_LOCAL_MACHINE, key.c_str(), L"ProfileImagePath", RRF_RT_REG_SZ, nullptr, directory, &size);
	}

	return to_posix(directory);
}

/** Puts texts one after the other into the buffer of the caller. */
class Texts
{
public:
	Texts(char *buffer, size_t size) : _next(buffer), _left(size) {}

	char *add(const std::string &text)
	{
		char *start = _next;

		if (text.size() >= _left) {
			_left = 0;
			return nullptr;
		}

		memcpy(start, text.c_str(), text.size() + 1);
		_next += text.size() + 1;
		_left -= text.size() + 1;
		return start;
	}

	bool is_full() const { return _left == 0; }

private:
	char *_next;
	size_t _left;
};

int fill_user(const Sid &sid, struct passwd *entry, char *buffer, size_t size, struct passwd **result)
{
	const std::string name = sid ? name_of(sid, false) : std::string();
	*result = nullptr;

	if (name.empty()) {
		return 0; // no such user is not an error
	}

	Texts texts(buffer, size);
	entry->pw_uid = sid.id();
	entry->pw_gid = own_group().id();
	entry->pw_name = texts.add(name);
	entry->pw_passwd = texts.add("*");
	entry->pw_gecos = texts.add("");
	entry->pw_dir = texts.add(home_of(sid));
	entry->pw_shell = texts.add("cmd.exe");

	if (texts.is_full()) {
		return ERANGE;
	}

	*result = entry;
	return 0;
}

int fill_group(const Sid &sid, struct group *entry, char *buffer, size_t size, struct group **result)
{
	const std::string name = sid ? name_of(sid, true) : std::string();
	*result = nullptr;

	if (name.empty()) {
		return 0;
	}

	static char *no_members[] = {nullptr};
	Texts texts(buffer, size);
	entry->gr_gid = sid.id();
	entry->gr_name = texts.add(name);
	entry->gr_passwd = texts.add("*");
	entry->gr_mem = no_members;

	if (texts.is_full()) {
		return ERANGE;
	}

	*result = entry;
	return 0;
}

Sid user_with(uid_t uid) { return uid == own_user().id() ? own_user() : own_user().neighbour(uid); }

Sid group_with(gid_t gid)
{
	if (gid == own_group().id()) {
		return own_group();
	}

	// Most groups of a user belong to the computer or to Windows itself, not to the domain
	const TOKEN_GROUPS &groups = token_information<TOKEN_GROUPS>(TokenGroups);

	for (DWORD i = 0; i < groups.GroupCount; i++) {
		const Sid sid(groups.Groups[i].Sid);

		if (sid.id() == gid) {
			return sid;
		}
	}

	return own_user().neighbour(gid);
}

constexpr size_t TEXT_SIZE = 2048; // names of accounts and the directory of a profile have at most 260 UTF-16 units each

// The results of the functions without _r, which the next call overwrites
char user_texts[TEXT_SIZE];
char login_text[TEXT_SIZE];
char group_texts[TEXT_SIZE];
struct passwd user_entry;
struct group group_entry;

} // namespace

} // namespace px4_posix

using namespace px4_posix;

int px4_posix_getpwnam_r(const char *name, struct passwd *entry, char *buffer, size_t size, struct passwd **result)
{
	return fill_user(find_by_name(name, false), entry, buffer, size, result);
}

int px4_posix_getpwuid_r(uid_t uid, struct passwd *entry, char *buffer, size_t size, struct passwd **result)
{
	return fill_user(user_with(uid), entry, buffer, size, result);
}

int px4_posix_getgrnam_r(const char *name, struct group *entry, char *buffer, size_t size, struct group **result)
{
	return fill_group(find_by_name(name, true), entry, buffer, size, result);
}

int px4_posix_getgrgid_r(gid_t gid, struct group *entry, char *buffer, size_t size, struct group **result)
{
	return fill_group(group_with(gid), entry, buffer, size, result);
}

struct passwd *px4_posix_getpwnam(const char *name)
{
	struct passwd *result;
	px4_posix_getpwnam_r(name, &user_entry, user_texts, TEXT_SIZE, &result);
	return result;
}

struct passwd *px4_posix_getpwuid(uid_t uid)
{
	struct passwd *result;
	px4_posix_getpwuid_r(uid, &user_entry, user_texts, TEXT_SIZE, &result);
	return result;
}

struct group *px4_posix_getgrnam(const char *name)
{
	struct group *result;
	px4_posix_getgrnam_r(name, &group_entry, group_texts, TEXT_SIZE, &result);
	return result;
}

struct group *px4_posix_getgrgid(gid_t gid)
{
	struct group *result;
	px4_posix_getgrgid_r(gid, &group_entry, group_texts, TEXT_SIZE, &result);
	return result;
}

uid_t px4_posix_getuid(void) { return own_user().id(); }

gid_t px4_posix_getgid(void) { return own_group().id(); }

int px4_posix_getgroups(int size, gid_t *list)
{
	const TOKEN_GROUPS &groups = token_information<TOKEN_GROUPS>(TokenGroups);
	const int count = static_cast<int>(groups.GroupCount);

	if (size != 0 && size < count) {
		return fail(EINVAL);
	}

	for (int i = 0; i < count && size != 0; i++) {
		list[i] = Sid(groups.Groups[i].Sid).id();
	}

	return count;
}

int px4_posix_getlogin_r(char *buffer, size_t size)
{
	const std::string name = name_of(own_user(), false);

	if (name.size() >= size) {
		return ERANGE;
	}

	memcpy(buffer, name.c_str(), name.size() + 1);
	return 0;
}

char *px4_posix_getlogin(void)
{
	px4_posix_getlogin_r(login_text, TEXT_SIZE);
	return login_text;
}
