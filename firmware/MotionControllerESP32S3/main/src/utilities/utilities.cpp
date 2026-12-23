// --------------------------------------------------------------------------------------
// Project: MicroManipulatorStepper
// License: MIT (see LICENSE file for full description)
//          All text in here must be included in any redistribution.
// Author:  M. S. (diffraction limited)
// --------------------------------------------------------------------------------------

#include <dirent.h>
#include <string>

#include "logging.h"
#include "utilities.h"
#include "platform/filesystem.h"

//*** FUNCTIONS *************************************************************************

std::vector<std::string> get_file_list(const char* dirname, bool include_dirs) {
  std::vector<std::string> file_list;

  std::string path = FileSystem::path(dirname);
  DIR* dir = opendir(path.c_str());
  if (dir == nullptr) {
    LOG_ERROR("Failed to open directory %s", dirname);
    return file_list; // return empty vector
  }

  struct dirent* entry;
  while ((entry = readdir(dir)) != nullptr) {
    if (entry->d_type != DT_DIR) {
      file_list.emplace_back(entry->d_name);
    } else if(include_dirs) {
      file_list.emplace_back(std::string("DIR ") + entry->d_name);
    }
  }

  closedir(dir);
  return file_list;
}
