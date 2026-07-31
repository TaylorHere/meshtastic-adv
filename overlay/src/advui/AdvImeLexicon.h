#pragma once
#include <cstddef>

namespace advui
{
namespace ime
{

struct Entry {
    const char *key;   // ASCII pinyin, ü as v
    const char *chars; // concatenated UTF-8 Hanzi only (no phrases)
};

const Entry *findExact(const char *key);
// Longest lexicon key that is a prefix of raw. Sets *matchLen to key length.
const Entry *findLongestPrefix(const char *raw, size_t *matchLen);

// UTF-8 helpers for Entry::chars (null-terminated concatenated Hanzi).
size_t utf8CharBytes(const char *p);
size_t utf8Count(const char *s);
const char *utf8At(const char *s, size_t index);

} // namespace ime
} // namespace advui
