// Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

//
// Created by Geoff Twardokus on 6/30/26.
//

#ifndef CV_DIGITAL_TWIN_CLI_HPP
#define CV_DIGITAL_TWIN_CLI_HPP

#include <cctype>
#include <string>
#include <vector>
#include <unordered_map>

/**
 * @brief Structure to hold parsed command-line arguments.
 *
 * This structure separates named options (e.g., `--output file.txt`, `-v`)
 * from positional arguments (e.g., input filenames).
 */
struct CommandLineArgs {
    /// Map of option names to their corresponding values.
    /// Flags without values will have an empty string as their value.
    std::unordered_map<std::string, std::string> options;

    /// List of positional (non-option) arguments.
    std::vector<std::string> positional;
};

/**
 * @brief Parses command-line arguments into a structured format.
 *
 * This function processes both long (`--option`) and short (`-o`) style
 * options. It also supports key-value pairs (e.g., `--input data.txt`) and
 * flag-style options (e.g., `--verbose`).
 * All arguments that do not start with '-' or '--' are treated as positional.
 *
 * @param argc The argument count, typically passed from `main()`.
 * @param argv The argument vector, typically passed from `main()`.
 * @return A CommandLineArgs structure containing parsed options and positional arguments.
 *
 * @note Options without values are treated as flags and stored with an empty string value.
 * @note The function does not perform validation on option names or expected values.
 *
 * @code
 * // Example usage:
 * // Command:
 * //   ./myapp --input data.txt -o output.log --verbose file1 file2
 *
 * CommandLineArgs args = parseArguments(argc, argv);
 *
 * // Access options:
 * std::string input = args.options["--input"];
 * std::string output = args.options["-o"];
 * bool verbose = args.options.count("--verbose") > 0;
 *
 * // Access positional arguments:
 * for (const auto& pos : args.positional) {
 *     std::cout << "Positional: " << pos << std::endl;
 * }
 * @endcode
 */
CommandLineArgs parseArguments(int argc, char* argv[]) {
    CommandLineArgs result;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        // Check if argument starts with '-' or '--'
        if (arg.rfind('-', 0) == 0) {
            const std::string& key = arg;
            std::string value;

            // If the next argument exists and is not another flag, treat it as a
            // value. Negative numbers (e.g. "-0.6") are values, not flags.
            if (i + 1 < argc) {
                const std::string next = argv[i + 1];
                const bool negative_number = next.size() > 1 && next[0] == '-' &&
                                             (std::isdigit(static_cast<unsigned char>(next[1])) || next[1] == '.');
                if (next.rfind("-", 0) != 0 || negative_number) {
                    value = argv[++i];
                }
            }

            result.options[key] = value;
        } else {
            result.positional.push_back(arg);
        }
    }

    return result;
}


#endif //CV_DIGITAL_TWIN_CLI_HPP
