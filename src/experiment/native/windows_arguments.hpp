#pragma once

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>

#include <iostream>
#include <string>
#include <utility>
#include <vector>

template <typename Function>
int runWithUtf8Arguments(int argc, wchar_t** argv, Function function) {
  std::vector<std::string> arguments;
  arguments.reserve(static_cast<std::size_t>(argc));
  for (int index = 0; index < argc; ++index) {
    int size = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, argv[index], -1,
                                   nullptr, 0, nullptr, nullptr);
    if (size <= 0) {
      std::cerr << "unable to decode command-line argument\n";
      return 2;
    }
    std::string argument(static_cast<std::size_t>(size), '\0');
    if (WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, argv[index], -1,
                            argument.data(), size, nullptr, nullptr) <= 0) return 2;
    argument.pop_back();
    arguments.push_back(std::move(argument));
  }
  std::vector<char*> pointers;
  pointers.reserve(arguments.size());
  for (auto& argument : arguments) pointers.push_back(argument.data());
  return function(argc, pointers.data());
}
#endif
