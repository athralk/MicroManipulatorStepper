// --------------------------------------------------------------------------------------
// Project: MicroManipulatorStepper - ESP32-S3 port
// License: MIT (see LICENSE file for full description)
//
// LittleFS on the 'littlefs' flash partition, mounted into the VFS. Replaces the
// arduino-pico LittleFS object. Files are accessed with the standard C stdio API.
// --------------------------------------------------------------------------------------

#pragma once

#include <string>
#include <stddef.h>

namespace FileSystem {
  constexpr const char* BASE_PATH = "/littlefs";

  // mounts the filesystem, formats the partition if mounting fails
  bool begin();
  bool info(size_t& used_bytes, size_t& total_bytes);

  // converts a file name like "joint0_x.dat" or "/joint0_x.dat" to a VFS path
  std::string path(const char* name);

  bool exists(const char* name);
}
