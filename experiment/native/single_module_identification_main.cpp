#include "single_module_identification.hpp"

#include "windows_arguments.hpp"

#include <iostream>
#include <string>
#include <utility>

int run(int argc, char **argv) {
  raitdog_parameter_identification::SingleModuleConfig config;
  std::string error;
  if (!raitdog_parameter_identification::SingleModuleIdentificationRunner::parseArguments(
          argc, argv, config, error)) {
    std::cerr << "single_module_identification: " << error << "\n\n"
              << raitdog_parameter_identification::SingleModuleIdentificationRunner::usage();
    return 2;
  }
  for (int index = 1; index < argc; ++index) {
    if (std::string(argv[index]) == "--help" || std::string(argv[index]) == "-h") {
      std::cout << raitdog_parameter_identification::SingleModuleIdentificationRunner::usage();
      return 0;
    }
  }
  return raitdog_parameter_identification::SingleModuleIdentificationRunner(std::move(config)).run();
}

#ifdef _WIN32
int wmain(int argc, wchar_t** argv) { return runWithUtf8Arguments(argc, argv, run); }
#else
int main(int argc, char** argv) { return run(argc, argv); }
#endif
