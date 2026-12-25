//////////////////////////////////////////////////////////////////////////
// Common header
// Copyright (c) (2022-), Bo Zhu, Mengdi Wang
// This file is part of MESO, whose distribution is governed by the LICENSE file.
//////////////////////////////////////////////////////////////////////////
#pragma once

#include <iostream>
//#include <fstream>

#include <fmt/core.h>
#include <fmt/format.h>
#include <fmt/color.h>
//fmt/ranges.h will override the format of Vector<T,d>
//#include <fmt/ranges.h>
//ideally we don't want to use standard list, queue and array

#include <nlohmann/json.hpp>

//#include <boost/filesystem.hpp>
#include <filesystem>
#include <cstdlib>//aero_solver (S7 P6, src/cirrus/IMPORT.md): DebugLogOn's getenv
#include <utility>//aero_solver (S7 P6, src/cirrus/IMPORT.md): Debug's forwarding

//namespace bf = boost::filesystem;
namespace fs = std::filesystem;

using json = nlohmann::json;

//
//namespace FileFunc {
//    void CreateDirectory(const fs::path path);
//}

namespace CommonConstants {
    constexpr double pi = 3.14159265358979;
    constexpr double g = (double)9.81;
}

namespace PhysicalUnits {
    constexpr double m = 1.0;
    constexpr double cm = 0.01;
    constexpr double mm = 1e-3;
    constexpr double s = 1.0;
    constexpr double ms = 1e-3;
}

template<class... Args>
void Info(const char* fmt_str, const Args&...args) {
    fmt::print("#     ");
    fmt::print(fmt::runtime(fmt_str), args...);
    fmt::print("\n");
}
void Info(const std::string& str);

//aero_solver (S7 P6, src/cirrus/IMPORT.md): the debug level, AIR_DEBUG_LOG set in the environment; Debug prints as Info when it is on
//(the per-step and per-solve lines, which were Info lines: FluidEuler.h)
inline bool DebugLogOn() {
    static const bool v = std::getenv("AIR_DEBUG_LOG") != nullptr;
    return v;
}
template<typename ...Args>
void Debug(const char* fmt_str, Args&&...args) {
    if (DebugLogOn()) Info(fmt_str, std::forward<Args>(args)...);
}

template<typename ...Args>
void Warn(const char* fmt_str, const Args&...args) {
    fmt::print(fg(fmt::color::yellow), "#     ");
    fmt::print(fg(fmt::color::yellow), fmt_str, args...);
    fmt::print("\n");
}
void Warn(const std::string& str);

template<typename ...Args>
void Error(const char* fmt_str, const Args&...args) {
    std::string msg = "#     " + fmt::format(fmt::runtime(fmt_str), args...) + "\n";
    fmt::print(fg(fmt::color::red), "{}", msg);//aero_solver: the formatted message as an argument, not as a format string (src/cirrus/IMPORT.md)
    throw msg;
}
void Error(const std::string& str);

template<typename ...Args>
void Pass(const char* fmt_str, const Args&...args) {
    fmt::print(fg(fmt::color::green), "#     ");
    fmt::print(fg(fmt::color::green), fmt_str, args...);
    fmt::print("\n");
}
void Pass(const std::string& str);

template <typename... Args>
void Assert(const bool flg, const char* fmt_str = "", const Args &...args) {
    if (!flg) {
        Error(fmt_str, args...);
    }
}


namespace Json {
	template<class T>
	T Value(json& j, const std::string key, const T default_value) {
		if (j.contains(key)) {
			T value = j.at(key);
			fmt::print(fg(fmt::color::green), "#     [=] Parse key ");
			fmt::print("{}", key);
			fmt::print(fg(fmt::color::green), " from json: ");
			fmt::print("{}\n", value);
			return value;
		}
		else {
			j[key] = default_value;
			fmt::print(fg(fmt::color::yellow), "#     [+] Can't parse key ");
			fmt::print("{}", key);
			fmt::print(fg(fmt::color::yellow), " in json, set to default value: ");
			fmt::print("{}\n", default_value);
			return default_value;
		}
	}

	template<class T>
	void Set_Non_Override(json& j, const std::string key, const T value) {
		if (!j.contains(key)) {
			j[key] = value;
		}
	}
}