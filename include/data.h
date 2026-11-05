#pragma once

#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

// WRITE
void CreateLog(const std::string& title, std::ofstream& log);
void CreateReport(const std::string& title, const std::string& content);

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
}