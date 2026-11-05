#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#include <iostream>
#include <stdexcept>
#include <iomanip>

#include "../include/data.h"

// WRITE

int CreateLog(const std::string& title, std::ofstream& log)
{
    std::filesystem::create_directories("data");

    std::string path = "data/" + title + ".csv";
    int copy = 0;

    if(!std::filesystem::exists(path))
    {
        copy = -1;
    }else{
        while (std::filesystem::exists(path))
        {
            path = "data/" + title + " (" + std::to_string(copy++) + ").csv";
        }
        --copy;
    }
    

    log.open(path, std::ios::out | std::ios::trunc);
    if (!log)
    {
        throw std::runtime_error("Failed to open log file: " + path);
    }

    log << std::setprecision(17);

    return copy;
}

int CreateReport(const std::string& title, const std::string& content)
{
    std::filesystem::create_directories("data");

    std::string path = "data/" + title + ".txt";
    int copy = 0;

    if(!std::filesystem::exists(path))
    {   
        copy = -1;
    }else{
        while (std::filesystem::exists(path))
        {
            path = "data/" + title + " (" + std::to_string(copy++) + ").txt";
        }
        --copy;
    }

    std::ofstream report(path, std::ios::out | std::ios::trunc);
    if (!report)
    {
        throw std::runtime_error("Failed to open report file: " + path);
    }

    report << content;
    report.flush();

    return copy;
}

int CreateReport(const std::string& title, std::ofstream& report, bool tmp)
{
    std::string dir = "data";
    if(tmp) dir += "/tmp";

    std::filesystem::create_directories(dir);

    dir += "/";

    std::string path = dir + title + ".txt";
    if(tmp) path += ".tmp";
    int copy = 0;

    if(!std::filesystem::exists(path))
    {   
        copy = -1;
    }else{
        while (std::filesystem::exists(path))
        {
            path = dir + title + " (" + std::to_string(copy++) + ").txt";
            if(tmp) path += ".tmp";
        }
        --copy;
    }

    report.open(path, std::ios::out | std::ios::trunc);
    if (!report)
    {
        throw std::runtime_error("Failed to open report file: " + path);
    }

    return copy;
}

void InitializeLog(const std::string& title, std::ofstream& log, const std::vector<std::string>& headers)
{
    std::string hLine = headers[0];
    std::ofstream report;

    CreateReport(title + "-init", report);
    AddReportEntry(report, "cols", headers.size());
    AddReportEntry(report, "cInd", 0);

    for(int i = 0; i < headers.size(); ++i)
    {
        if(i != 0) hLine += "," + headers[i];
        AddReportEntry(report, std::format("c{}Ttl", i), headers[i]);
        AddReportEntry(report, std::format("c{}Typ", i), "double");
        //AddReportEntry(report, headers[i], i);
    }

    hLine += "\n";
    log << hLine;
    log.flush();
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

// FILE

void PromoteTMP(const std::string& title)
{
    namespace fs = std::filesystem;

    fs::path tmpPath = fs::path("data") / "tmp" / (title + ".txt.tmp");
    fs::path finalPath = fs::path("data") / (title + ".txt");

    if (!fs::exists(tmpPath))
    {
        return; // nothing to move
    }

    // avoid overwriting an existing file
    int copy = 0;
    while (fs::exists(finalPath))
    {
        finalPath = fs::path("data") / (title + " (" + std::to_string(copy++) + ").txt");
    }

    fs::rename(tmpPath, finalPath);
}