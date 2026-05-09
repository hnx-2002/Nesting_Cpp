#include <filesystem>
#include <string>
#include <chrono>
#include <random>
#include <optional>
#include <memory>
#include "CLI11.hpp"
#include <spdlog/spdlog.h>

#include "config.h"
#include "opt/lbf_bpp.h"
#include "util/io.h"
#include "io/import.h"
#include "samplers/xoshiro.h"
#include "probs/bpp/io/import.h"
#include "probs/bpp/io/export.h"
#include "lib.h"
#include "consts.h"
#include "io/svg/layout_to_svg.h"
#include "io/svg/svg_util.h"
#include "io/dxf_util.h"

namespace fs = std::filesystem;
using namespace std::chrono_literals;

// Constants
const std::string OUTPUT_DIR = "output";
const std::string LIVE_DIR = "data/live";

int main(int argc, char** argv) {
    try {
        auto config = DEFAULT_SPARROW_CONFIG;

        // 1. Directory Setup
        fs::create_directories(OUTPUT_DIR);
        std::string log_file_path = OUTPUT_DIR + "/log.txt";

        // 2. Logger Initialization
#ifdef NDEBUG
        init_logger(LOG_LEVEL_FILTER_RELEASE, log_file_path);
#else
        init_logger(LOG_LEVEL_FILTER_DEBUG, log_file_path);
#endif

        // 3. CLI Parsing (Conceptualized via a common library like CLI11)
        // In Rust, 'clap' handles this; in C++, we define the args struct.
        MainCli args;
        args.parse(argc, argv);

        // 4. Time Calculation
        std::chrono::seconds explore_dur, compress_dur;

        if (args.global_time && !args.exploration && !args.compression) {
            auto gt = std::chrono::seconds(*args.global_time);
            explore_dur = std::chrono::duration_cast<std::chrono::seconds>(gt * DEFAULT_EXPLORE_TIME_RATIO);
            compress_dur = std::chrono::duration_cast<std::chrono::seconds>(gt * DEFAULT_COMPRESS_TIME_RATIO);
        }
        else if (!args.global_time && args.exploration && args.compression) {
            spdlog::warn("[MAIN] no time limit specified");
            explore_dur = std::chrono::seconds(*args.exploration);
            compress_dur = std::chrono::seconds(*args.compression);
        }
        else {
            std::cerr << "[MAIN] no time limit specified, using defaults\n";
            explore_dur = std::chrono::duration_cast<std::chrono::seconds>(600s * DEFAULT_EXPLORE_TIME_RATIO);
            compress_dur = std::chrono::duration_cast<std::chrono::seconds>(600s * DEFAULT_COMPRESS_TIME_RATIO);
        }

        config.expl_cfg.time_limit = explore_dur;
        config.cmpr_cfg.time_limit = compress_dur;

        if (args.early_termination) {
            config.expl_cfg.max_conseq_failed_attempts = DEFAULT_MAX_CONSEQ_FAILS_EXPL;
            config.cmpr_cfg.shrink_decay = ShrinkDecayStrategy::FailureBased(DEFAULT_FAIL_DECAY_RATIO_CMPR);
            spdlog::info("[MAIN] early termination enabled!");
        }

        if (args.rng_seed) {
            config.rng_seed = static_cast<size_t>(*args.rng_seed);
        }
        spdlog::info("[MAIN] configured to explore for {}s and compress for {}s",
            explore_dur.count(), compress_dur.count());

        // 5. RNG Setup
        Xoshiro256PlusPlus rng(1);
        if (config.rng_seed) {
            uint64_t seed = static_cast<uint64_t>(*config.rng_seed);
            spdlog::info("[MAIN] using seed: {}", seed);
            rng.seed_from_u64(seed);
        }
        else {
            spdlog::warn("[MAIN] no seed provided, using device entropy");
            rng.seed_from_device();
        }

        auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        spdlog::info("[MAIN] system time: {}", std::ctime(&now));
        // 6. Data Import
        //const auto [ext_instance, ext_solution] = read_bpp_input(args.input);
        const ExtBPInput ext_input(args.input);

        Importer importer(
            config.cde_config,
            config.poly_simpl_tolerance,
            config.min_item_separation,
            config.container_sep,
            config.narrow_concavity_cutoff_ratio
        );

        const auto instance = import_instance(importer, ext_input.instance);

        std::optional<BPSolution> initial_solution;
        if (ext_input.solution) {
            initial_solution = import_solution(instance, *ext_input.solution);
        }
        //info!("[MAIN] loaded instance {} with #{} items", ext_instance.name, instance.total_item_qty());

        // 7. Exporter Setup
        std::optional<std::string> final_svg_path = OUTPUT_DIR + "/final_" + ext_input.instance.name + ".svg";

        std::optional<std::string> intermediate_svg_dir;
#ifndef FEATURE_ONLY_FINAL_SVG
        intermediate_svg_dir = OUTPUT_DIR + "/sols_" + ext_input.instance.name;
#endif

        std::optional<std::string> live_svg_path;
#ifdef FEATURE_LIVE_SVG
        live_svg_path = LIVE_DIR + "/.live_solution.svg";
#endif

        //SvgExporter svg_exporter(final_svg_path, intermediate_svg_dir, live_svg_path);
        //CtrlCTerminator ctrlc_terminator;

        // 8. Optimization Loop
        //auto solution = sparrow::optimize(
        //    instance,
        //    rng,
        //    svg_exporter,
        //    ctrlc_terminator,
        //    config.expl_cfg,
        //    config.cmpr_cfg,
        //    initial_solution
        //);
        BPSolution sol = LBFOptimizerBP(instance, LBF_SAMPLE_CONFIG, rng).solve();

        // 9. Final Output
        std::string json_path = OUTPUT_DIR + "/final_" + ext_input.instance.name + ".json";
        auto json_output = ExtBPOutput{
            ext_input.instance,
            export_solution(instance, sol, get_epoch())
        };

        write_json(json_output, json_path, spdlog::level::info);

        int i = 0;
        //const SvgDrawOptions svg_def_options;
        sol.layout_snapshots.for_each_value([&](const auto& s_layout) {
            // 1. Construct the file path
            std::string filename = std::format("/sol_{}.svg", i);
            std::string svg_path = OUTPUT_DIR + filename;
            std::string svg_content;
            svg_content.reserve(4096);
            // 2. Convert layout to SVG
            const auto svg = s_layout_to_svg(s_layout, instance, DRAW_OPTIONS, "");

            // 3. Write to file
            write_svg(svg.root, svg_content);
            std::ofstream file(svg_path);
            if (file.is_open()) {
                file << svg_content;
                file.close();
                std::string absolute_path = fs::canonical(svg_path).string();

                spdlog::info("[IO] svg exported to file://{}", absolute_path);
            }
            else {
                std::cerr << "Failed to open file for writing: " << svg_path << std::endl;
            }
            i++; // Increment the counter for the next iteration
            });
    }
    catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}