#pragma once
// Where this repository's source folder is, so the nodes can read CSV files from it (editing them needs no
// rebuild). Same rules as folding_drone/source_paths.py.

#include <cstdlib>
#include <filesystem>
#include <string>
#include <system_error>

#ifndef MORPHOCOPTER_MPC_SOURCE_ROOT
#error "MORPHOCOPTER_MPC_SOURCE_ROOT must be defined by CMakeLists.txt"
#endif

namespace cpp_folding_drone
{

// The cloned repository: MORPHOCOPTER_MPC_ROOT if set, otherwise the source folder this package was built from.
inline std::string repo_root()
{
    const char * env = std::getenv("MORPHOCOPTER_MPC_ROOT");
    std::string root = (env != nullptr && *env != '\0') ? std::string(env) : std::string(MORPHOCOPTER_MPC_SOURCE_ROOT);
    while (root.size() > 1 && root.back() == '/') {
        root.pop_back();
    }
    return root;
}

// Controller CSV logs: <workspace>/log/custom_logs/folding_drone/log_files/, where <workspace> is the folder above
// src/ when the repository is cloned into <workspace>/src/, otherwise the repository itself. Created if missing.
inline std::string log_dir()
{
    namespace fs = std::filesystem;
    const fs::path root(repo_root());
    const fs::path workspace = (root.parent_path().filename() == "src") ? root.parent_path().parent_path() : root;
    const fs::path dir = workspace / "log" / "custom_logs" / "folding_drone" / "log_files";
    std::error_code ec;
    fs::create_directories(dir, ec);
    return dir.string() + "/";
}

}  // namespace cpp_folding_drone
