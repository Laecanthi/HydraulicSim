#pragma once

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#include <format>

// WRITE
int CreateLog(const std::string& title, std::ofstream& log);
int CreateReport(const std::string& title, const std::string& content);
int CreateReport(const std::string& title, std::ofstream& report, bool tmp = false);
void InitializeLog(const std::string& title, std::ofstream& log, const std::vector<std::string>& headers);
template <typename T>
void AddReportEntry(std::ofstream& report, const std::string& key, const T& value)
{
    report << std::format("{}: {}\n", key, value);
    //report << key << ": " << value << "\n";
    report.flush();
};

// READ
std::unordered_map<std::string, std::vector<double>> ReadCSV(const std::string& path);

template <typename T>
T GetReportValue(const std::string& path, const std::string& key)
{
    std::ifstream file(path);
    if (!file)
    {
        throw std::runtime_error("Could not open file: " + path);
    }

    std::string line;
    while (std::getline(file, line))
    {
        if (line.empty())
            continue;

        const std::size_t pos = line.find(':');
        if (pos == std::string::npos)
            continue; // skip malformed lines

        std::string thisKey = line.substr(0, pos);
        std::string valueStr = line.substr(pos + 2); // skip ": "

        if (thisKey == key)
        {
            std::istringstream iss(valueStr);
            T value;
            iss >> value;

            if (!iss)
            {
                throw std::runtime_error("Could not parse value for key: " + key);
            }

            return value;
        }
    }

    throw std::runtime_error("Key not found: " + key);
};

// FILE
void PromoteTMP(const std::string& title);