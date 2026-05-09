#pragma once

#include <iostream>
#include <fstream>
#include <filesystem>
#include <string>
#include <optional>
#include <chrono>

#include "probs/bpp/io/ext_repr.h"
#include "io/svg/svg_builder.h"
#include "consts.h"
// Library headers
#include "CLI11.hpp"
#include "spdlog/spdlog.h"
#include "spdlog/sinks/stdout_color_sinks.h"
#include "spdlog/sinks/basic_file_sink.h"
#include "nlohmann/json.hpp"

namespace fs = std::filesystem;
using json = nlohmann::json;

// Global Epoch for timing (similar to your Rust 'use crate::EPOCH')
auto const START_TIME = std::chrono::steady_clock::now();

// --- 1. CLI Arguments ---
struct MainCli {
    std::string input;
    std::optional<uint64_t> global_time;
    std::optional<uint64_t> exploration;
    std::optional<uint64_t> compression;
    bool early_termination = false;
    std::optional<uint64_t> rng_seed;

    void parse(int argc, char** argv) {
        CLI::App app{ "Solve Bin Packing Problem" };
        /// Path to input file (mandatory)
        app.add_option("-i,--input", input, "Path to input JSON file")
            ->required()
            ->check(CLI::ExistingFile);
        /// Global time limit in seconds (mutually exclusive with -e and -c)
        auto* g_time = app.add_option("-t,--global_time", global_time, "Global time limit (s)");
        /// Exploration time limit in seconds (requires compression time)
        auto* exp = app.add_option("-e,--exploration", exploration, "Exploration phase limit (s)");
        /// Compression time limit in seconds (requires exploration time)
        auto* comp = app.add_option("-c,--compression", compression, "Compression phase limit (s)");

        g_time->excludes(exp)->excludes(comp);
        exp->needs(comp);
        comp->needs(exp);
        /// Enable early and automatic termination
        //Just include the flag to set to true.
        app.add_flag("-x,--early_termination", early_termination, "Enable early termination");
        app.add_option("-s,--rng_seed", rng_seed, "Fixed seed for RNG");

        try {
            app.parse(argc, argv);
        }
        catch (const CLI::ParseError& e) {
            // This handles the --help flag or bad arguments correctly
            exit(app.exit(e));
        }
    }
};

// --- 2. Logger Initialization ---
void init_logger(const LogLevel level_filter, const std::string& log_path) {
    // Remove old log file
    fs::remove(log_path);

    auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(log_path, true);

    // Custom formatting: [%L] = Level, %H:%M:%S = Time, %t = Thread ID
    // Note: spdlog uses its own internal clock; for relative time since EPOCH, 
    // you'd typically use a custom flag or post-process.
    spdlog::set_pattern("[%L] [%H:%M:%S] <%t> %v");

    auto logger = std::make_shared<spdlog::logger>("multi_sink", spdlog::sinks_init_list({ console_sink, file_sink }));
    spdlog::set_default_logger(logger);
    if (level_filter == LogLevel::Info)
        spdlog::set_level(spdlog::level::info);
    else
        spdlog::set_level(spdlog::level::debug);

    spdlog::info("[EPOCH START]");
}

struct ExtBPOutput {
    ExtBPInstance instance;
    ExtBPSolution solution;
};
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(ExtBPOutput, instance, solution)


// --- 3. JSON Parsing ---
struct ExtBPInput {
    ExtBPInstance instance;
    std::optional<ExtBPSolution> solution = std::nullopt;

    //read_bpp_input
    ExtBPInput(const fs::path & path) {
        std::ifstream file(path);
        if (!file.is_open()) throw std::runtime_error("Could not read input file");

        json j;
        file >> j;

        if (j.contains("solution")) {
            // It's a full output (Instance + Solution)
            auto output = j.get<ExtBPOutput>();
            instance = output.instance;
            solution = output.solution;
        }
        else {
            // It's just an instance
            instance = j.get<ExtBPInstance>();
        }
    }
};

// --- 4. SVG and Filesystem ---
void save_svg_to_file(const SvgElement& root, const fs::path& path, spdlog::level::level_enum log_lvl) {
    // 1. Make sure the parent directory exists
    // fs::create_directories is the equivalent of Rust's fs::create_dir_all
    if (path.has_parent_path()) {
        std::error_code ec;
        fs::create_directories(path.parent_path(), ec);
        if (ec) {
            throw std::runtime_error("Could not create parent directory: " + ec.message());
        }
    }

    // 2. Convert the SvgElement tree into a single string
    std::string out;
    out.reserve(4096); // Optimization: pre-allocate some memory

    // Standard SVG header for compatibility with browsers/viewers
    out.append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");

    // Call recursive function
    write_svg(root, out);

    // 3. Write string to the physical file
    std::ofstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("Failed to open file for writing: " + path.string());
    }
    file << out;
    file.close();

    // 4. Log the result with canonicalized path
    try {
        // fs::canonical requires the file to exist (which it now does)
        std::string absolute_path = fs::canonical(path).string();
        spdlog::log(log_lvl, "[IO] svg exported to file://{}", absolute_path);
    }
    catch (const fs::filesystem_error&) {
        // Fallback to absolute path if canonicalization fails
        spdlog::log(log_lvl, "[IO] svg exported to file://{}", fs::absolute(path).string());
    }
}

template <typename T>
void write_json(const T& data, const fs::path& path, spdlog::level::level_enum log_lvl) {
    // 1. Create and open the file
    std::ofstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("Could not create file: " + path.string());
    }

    // 2. Serialize to JSON (pretty-printed with 4 spaces)
    // This automatically calls the to_json functions we wrote earlier
    nlohmann::json j = data;
    file << j.dump(4);

    // Explicitly close to ensure buffer is flushed before canonicalization
    file.close();

    // 3. Log the exported path
    try {
        // fs::canonical handles the "file://" URI-style absolute path logic
        std::string absolute_path = fs::canonical(path).string();

        // spdlog::log allows passing the level as a variable
        spdlog::log(log_lvl, "[IO] json exported to file://{}", absolute_path);
    }
    catch (const fs::filesystem_error& e) {
        // Fallback if canonicalization fails
        spdlog::error("Could not canonicalize path: {}", e.what());
    }
}

