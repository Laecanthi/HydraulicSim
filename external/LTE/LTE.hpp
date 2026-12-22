#pragma once

// for error handling
#include <algorithm>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <string>
#include <string_view>
#include <utility>
#include <fstream>
#include <iostream>

// for parsing
#include <any>
#include <unordered_map>

namespace LTE
{
    // FNV-1a 64-bit hash
    constexpr std::uint64_t hash_sv(std::string_view sv) noexcept {
        std::uint64_t hash = 14695981039346656037ULL;
        for (unsigned char c : sv) {
            hash ^= c;
            hash *= 1099511628211ULL;
        }
        return hash;
    }

    // literal for cleaner case labels
    constexpr std::uint64_t operator""_lte(const char* str, size_t len) noexcept {
        return hash_sv(std::string_view{str, len});
    }

    /***********     ERROR HANDLING     ***********/

    enum class Severity : std::uint8_t
    {
        Warning, // LTE can continue as normal, does not print details
        Error, // LTE may have faulty results, does print details
        Fatal // LTE cannot continue, prints details and aborts
    };

    enum class Code : std::uint32_t
    {
        Unknown,
        FileNotFound,
        LineOutOfRange,
        UnusedVariable,
        InvalidCommand,
        InvalidData,
        InvalidDataType,
        MissingModifier
    };

    using ErrorInfo = std::pair<Severity, std::string_view>;

    struct SourceLoc {
        std::uint32_t line = 0;
        std::uint32_t column = 0;
        std::string_view text;          // the offending line, may be empty
    };

    constexpr ErrorInfo Info(Code c) noexcept {
        switch (c) {
            case Code::Unknown:         return {Severity::Fatal,   "Unknown error occurred!"};
            case Code::FileNotFound:    return {Severity::Fatal,   "File not found at path: {}"};
            case Code::LineOutOfRange:  return {Severity::Error,   "Line out of range: {}"};
            case Code::UnusedVariable:  return {Severity::Warning, "Unused variable '{}'"};
            case Code::InvalidCommand:  return {Severity::Error, "Invalid command '{}'"};
            case Code::InvalidData:     return {Severity::Error, "Invalid data '{}'"};
            case Code::InvalidDataType: return {Severity::Error, "Invalid data type '{}', expected '{}'"};
            case Code::MissingModifier: return {Severity::Fatal, "Missing modifier"};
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
            std::fprintf(stderr, "   %s | %.*s\n", lineLabel.c_str(), static_cast<int>(sourceLine.size()), sourceLine.data());
            std::fprintf(stderr, "   %*s | %s^\n", static_cast<int>(lineLabel.size()), "", padding.c_str());
        }
    }

    template <typename... Args>
    void Throw(Code c, SourceLoc loc, const Args&... args)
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

        std::fprintf(stderr, "[LTE]: %s (code %u) at ln: %u, c: %u: %s\n",
            label.data(), static_cast<unsigned>(c), loc.line, loc.column, formattedMsg.c_str());

        if(severity != Severity::Warning) detail::printSnippet(loc.line, loc.column, loc.text);

        if(severity == Severity::Fatal) std::abort();
    }

    /***********     PARSING     ***********/

    // global variables
    SourceLoc location; // source location for parser
    std::uint32_t id[4] = {}; // ids, zero initialized

    std::unordered_map<std::uint32_t, std::any> data; // all data


    enum class Modifier : std::uint8_t
    {
        none,
        id,
        id1,
        id2,
        id3,
        start,
        end
    };

    constexpr std::string_view Trim(std::string_view line) {
        constexpr std::string_view whitespace = " \t\r\n";

        size_t start = line.find_first_not_of(whitespace);
        if (start == std::string_view::npos) {
            return {}; // Line is completely empty or only whitespace
        }

        size_t end = line.find_last_not_of(whitespace);
        return line.substr(start, end - start + 1);
    }

    constexpr std::string_view GetLine(std::string_view file_contents, size_t target_line, size_t& current_line) {
        size_t pos = 0;

        while (pos <= file_contents.size()) {
            size_t end = file_contents.find('\n', pos);

            if (current_line == target_line) {
                if (end == std::string_view::npos) {
                    return file_contents.substr(pos);
                }
                return file_contents.substr(pos, end - pos);
            }

            if (end == std::string_view::npos) {
                break; // Reached end of file before finding target_line
            }

            pos = end + 1;
            ++current_line;
        }

        Throw(Code::LineOutOfRange, location, target_line);

        return {}; // Target line doesn't exist
    }


    inline void HandleCommand(std::string_view cmd, Modifier mod = Modifier::none, std::any value)
    {
        switch(hash_sv(cmd))
        {
            default:
                Throw(Code::InvalidCommand, location, cmd);
                break;

            case "print"_lte:
                if(value.type() == typeid(std::string_view))
                {
                    std::printf("%s\n", value);
                }else{
                    Throw(Code::InvalidDataType, location, value.type().name(), "std::string_view");
                }
                break;

            case "create"_lte:
                int iid = 0;

                switch(mod)
                {
                    case Modifier::id1: iid = 1;
                    case Modifier::id2: iid = 2;
                    case Modifier::id3: iid = 3;
                }

                if (auto* value_ptr = std::any_cast<std::string_view>(&value))
                {
                    switch(hash_sv(*value_ptr))
                    {
                        default:            Throw(Code::InvalidData, location, value);
                        case "int"_lte:     data[id[iid]] = (int) 0;
                        case "float"_lte:   data[id[iid]] = (float) 0.0f;
                        case "Vec2"_lte:    data[id[iid]] = Vec2{0.0f, 0.0f};
                    } 
                }else{
                    Throw(Code::InvalidDataType, location, value.type().name(), "std::string_view");
                }
                break;
        }
    }
}