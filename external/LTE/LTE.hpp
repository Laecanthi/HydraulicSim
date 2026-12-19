#pragma once

#include <any>
#include <algorithm>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <flat_map>
#include <format>
#include <string>
#include <string_view>
#include <utility>

namespace LTE
{
    // Error handling

    enum class Severity : std::uint8_t
    {
        Warning, // LTE can continue as normal
        Error, // LTE may have faulty results
        Fatal // LTE cannot continue
    };

    enum class Code : std::uint32_t
    {
        Unknown,
        UnusedVariable
    };

    using ErrorInfo = std::pair<Severity, std::string_view>;

    struct SourceLoc {
        std::uint32_t line = 0;
        std::uint32_t column = 0;
        std::string_view text;          // the offending line, may be empty
    };

    constexpr ErrorInfo Info(Code c) noexcept {
        switch (c) {
            case Code::Unknown:        return {Severity::Fatal,   "Unknown error occurred!"};
            case Code::UnusedVariable: return {Severity::Warning, "Unused variable '{}'"};
            // ...
        }
        std::unreachable();
    }

    namespace detail
    {
        inline void printSnippet(uint32_t lineNum, uint32_t colNum, std::string_view sourceLine)
        {
            if (sourceLine.empty()) return;

            // Strip trailing \r or \n if the caller passed a raw line slice
            while (!sourceLine.empty() && (sourceLine.back() == '\n' || sourceLine.back() == '\r')) {
                sourceLine.remove_suffix(1);
            }

            // Convert 1-based column to 0-based offset, clamped safely within line bounds
            size_t colOffset = (colNum > 0) ? static_cast<size_t>(colNum - 1) : 0;
            colOffset = std::min(colOffset, sourceLine.size());

            // Preserve leading tabs so the caret aligns accurately with the text above it
            std::string padding;
            padding.reserve(colOffset);
            for (size_t i = 0; i < colOffset; ++i) {
                padding.push_back(sourceLine[i] == '\t' ? '\t' : ' ');
            }

            std::string lineLabel = std::to_string(lineNum);
            std::fprintf(stderr, "   %s | %s\n", lineLabel.c_str(), sourceLine.data());
            std::fprintf(stderr, "   %*s | %s^\n", static_cast<int>(lineLabel.size()), "", padding.c_str());
        }
    }

    template <typename... Args>
    void Throw(Code c, SourceLoc loc, Args&... args)
    {
        const auto& [severity, msg] = Info(c);

        // Format the message using any passed arguments
        std::string formattedMsg = (sizeof...(Args) > 0)
            ? std::vformat(msg, std::make_format_args(args...))
            : std::string(msg);

        std::string_view label = [severity] {
            switch (severity) {
                case Severity::Warning: return "Warning";
                case Severity::Error:   return "Error";
                case Severity::Fatal:   return "Fatal error";
            }
            return "Error";
        }();

        std::fprintf(stderr, "[LTE]: %s (code %d) at ln: %d, c: %d: %s\n",
            label.data(), c, loc.line, loc.column, formattedMsg.c_str());

        detail::printSnippet(loc.line, loc.column, loc.text);

        if(severity == Severity::Fatal) std::abort();
    }
}