#include "single_module_compensation.hpp"

#include <iostream>
#include <string>
#include <utility>

int main(int argc, char** argv) {
  raitdog_parameter_identification::CompensationTestConfig config;
  std::string error;
  if (!raitdog_parameter_identification::CompensationTestRunner::parseArguments(
          argc, argv, config, error)) {
    std::cerr << "single_module_compensation_test: " << error << "\n\n"
              << raitdog_parameter_identification::CompensationTestRunner::usage();
    return 2;
  }
  for (int index = 1; index < argc; ++index) {
    if (std::string(argv[index]) == "--help" || std::string(argv[index]) == "-h") {
      std::cout << raitdog_parameter_identification::CompensationTestRunner::usage();
      return 0;
    }
  }
  return raitdog_parameter_identification::CompensationTestRunner(std::move(config)).run();
}
