#ifndef _DISMISS_PHRASE_H_
#define _DISMISS_PHRASE_H_

#include <algorithm>
#include <array>
#include <cstddef>
#include <string>
#include <string_view>

/**
 * Return true if an STT transcript is a direct user dismissal/silence command
 * (e.g. "退下", "保持安静", "安静点吧") rather than general conversation.
 */
inline bool IsDismissPhrase(std::string_view text) {
    static constexpr size_t kMaxNormalizedBytes = 45;
    static constexpr std::array<std::string_view, 25> kUtf8Punctuation = {
        "，", "。", "！", "？", "、", "；", "：",           "…", "～", "—",  "“",  "”", "‘", "’",
        "（", "）", "「", "」", "《", "》", "\xE3\x80\x80", "·", "．", "，", "！",
    };
    static constexpr std::array<std::string_view, 19> kLeadingPrefixes = {
        "小度小度", "小智小智", "你可以", "麻烦你", "小度", "小智", "好了", "好的", "行了", "那你",
        "请你",     "麻烦",     "你先",   "给我",   "请",   "先",   "你",   "都",   "就",
    };
    static constexpr std::array<std::string_view, 12> kTrailingSuffixes = {
        "一会儿", "一下", "一点", "吧", "了", "啊", "呀", "哦", "哈", "呢", "嘛", "点",
    };
    static constexpr std::array<std::string_view, 26> kDismissKeywords = {
        "退下",     "保持安静", "安静",     "闭嘴",     "别说话",   "不要说话", "别说了",
        "不要说了", "别出声",   "不出声",   "别吵",     "结束对话", "停止对话", "退出对话",
        "关闭对话", "结束聊天", "停止聊天", "进入静默", "保持静默", "静默",     "静音",
        "休眠",     "进入休眠", "待机",     "去休息",   "休息",
    };

    auto is_ascii_skip = [](unsigned char c) {
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            return true;
        }
        return std::string_view(
                   ".,!?;:~-_'\""
                   "()[]")
                   .find(static_cast<char>(c)) != std::string_view::npos;
    };

    std::string normalized;
    normalized.reserve(std::min<size_t>(text.size(), kMaxNormalizedBytes + 4));

    for (size_t i = 0; i < text.size();) {
        const auto c = static_cast<unsigned char>(text[i]);
        if (c < 0x80) {
            if (!is_ascii_skip(c)) {
                normalized.push_back(static_cast<char>(c));
                if (normalized.size() > kMaxNormalizedBytes) {
                    return false;
                }
            }
            ++i;
            continue;
        }

        bool matched_punct = false;
        for (std::string_view p : kUtf8Punctuation) {
            if (text.substr(i).starts_with(p)) {
                i += p.size();
                matched_punct = true;
                break;
            }
        }
        if (!matched_punct) {
            normalized.push_back(text[i]);
            if (normalized.size() > kMaxNormalizedBytes) {
                return false;
            }
            ++i;
        }
    }

    if (normalized.empty()) {
        return false;
    }

    std::string_view core(normalized);
    for (int pass = 0; pass < 3 && !core.empty(); ++pass) {
        bool stripped = false;
        for (std::string_view prefix : kLeadingPrefixes) {
            if (core.starts_with(prefix)) {
                core.remove_prefix(prefix.size());
                stripped = true;
                break;
            }
        }
        if (!stripped) {
            break;
        }
    }

    for (int pass = 0; pass < 3 && !core.empty(); ++pass) {
        bool stripped = false;
        for (std::string_view suffix : kTrailingSuffixes) {
            if (core.ends_with(suffix)) {
                core.remove_suffix(suffix.size());
                stripped = true;
                break;
            }
        }
        if (!stripped) {
            break;
        }
    }

    if (core.empty()) {
        return false;
    }

    for (std::string_view kw : kDismissKeywords) {
        if (core == kw) {
            return true;
        }
    }
    return false;
}

#endif  // _DISMISS_PHRASE_H_
