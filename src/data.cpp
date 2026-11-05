#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include <iostream>
#include <stdexcept>

#include "../include/data.h"

// WRITE

void CreateLog(const std::string& title, std::ofstream& log)
{
    std::filesystem::create_directories("data");

    std::string path = "data/" + title + ".csv";
    int copy = 0;

    while (std::filesystem::exists(path))
    {
        path = "data/" + title + " (" + std::to_string(copy++) + ").csv";
    }

    log.open(path, std::ios::out | std::ios::trunc);
    if (!log)
    {
        throw std::runtime_error("Failed to open log file: " + path);
    }
}

void CreateReport(const std::string& title, const std::string& content)
{
    std::filesystem::create_directories("data");

    std::string path = "data/" + title + ".txt";
    int copy = 0;

    while (std::filesystem::exists(path))
    {
        path = "data/" + title + " (" + std::to_string(copy++) + ").txt";
    }

    std::ofstream report(path, std::ios::out | std::ios::trunc);
    if (!report)
    {
        throw std::runtime_error("Failed to open report file: " + path);
    }

    report << content;
    report.flush();
}

// READ

std::unordered_map<std::string, std::vector<double>> ReadCSV(const std::string& path)
{
    std::ifstream file(path);
    if (!file)
    {
        throw std::runtime_error("Could not open CSV file: " + path);
    }

    std::string line;
    std::getline(file, line);

    std::stringstream headerStream(line);
    std::vector<std::string> headers;
    std::string header;

    while (std::getline(headerStream, header, ','))
    {
        headers.push_back(header);
    }

    std::unordered_map<std::string, std::vector<double>> data;
    for (const auto& h : headers)
    {
        data[h] = {};
    }

    while (std::getline(file, line))
    {
        if (line.empty())
            continue;

        std::stringstream rowStream(line);
        std::string value;
        size_t col = 0;

        while (std::getline(rowStream, value, ','))
        {
            if (col >= headers.size())
                break;

            data[headers[col]].push_back(std::stod(value));
            ++col;
        }
    }

    return data;
}