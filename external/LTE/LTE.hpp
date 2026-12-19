#pragma once

#include <any>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <flat_map>
#include <format>
#include <print>
#include <string>
#include <string_view>
#include <utility>

namespace LTE
{
    // Error handling

    enum Severity 
    {
        Warning, // LTE can continue as normal
        Error, // LTE may have faulty results
        Fatal // LTE cannot continue
    };

    using enum Severity;

    using ErrorInfo = std::pair<Severity, std::string_view>;
    using ErrorLoc = std::pair<uint32_t, uint32_t>;

    inline const std::flat_map<uint32_t, ErrorInfo> errorCodes = 
    {
        {0, {Fatal, "Unknown error occured!"}},
        {1, {Warning, "Unused variable '{}'"}},
        {2, {Error,   "Expected '{}' after '{}'"}},
        {3, {Fatal,   "Failed to open file '{}'"}}
    };

    inline void printSnippet(FILE* out, uint32_t lineNum, uint32_t colNum, std::string_view sourceLine)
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
        std::println(out, "   {} | {}", lineLabel, sourceLine);
        std::println(out, "   {:>{}} | {}^", "", lineLabel.size(), padding);
    }

    template <typename... Args>
    inline void Throw(uint32_t code, ErrorLoc loc, std::string_view sourceLine = {}, Args&&... args)
    {
        auto it = errorCodes.find(code);
        const auto& [severity, msg] = (it != errorCodes.end()) 
            ? it->second 
            : errorCodes.at(0);

        // Format the message using any passed arguments
        std::string formattedMsg = (sizeof...(Args) > 0)
            ? std::vformat(msg, std::make_format_args(args...))
            : std::string(msg);

        // Using stderr ensures nothing gets buffered/lost needed to abbort
        FILE* out = (severity == Severity::Fatal) ? stderr : stdout;

        std::string_view label = [severity] {
            switch (severity) {
                case Severity::Warning: return "Warning";
                case Severity::Error:   return "Error";
                case Severity::Fatal:   return "Fatal error";
            }
            return "Error";
        }();

        std::println(out, "[LTE]: {} (code {}) at ln: {}, c: {}: {}",
            label, code, loc.first, loc.second, formattedMsg);

        printSnippet(out, loc.first, loc.second, sourceLine);

        if(severity == Severity::Fatal) std::abort();
    }
}