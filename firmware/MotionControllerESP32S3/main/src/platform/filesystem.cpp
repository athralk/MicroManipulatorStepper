#include "filesystem.h"

#include <sys/stat.h>
#include "esp_littlefs.h"

namespace {
  constexpr const char* PARTITION_LABEL = "littlefs";
}

namespace FileSystem {

bool begin() {
  esp_vfs_littlefs_conf_t conf = {};
  conf.base_path = BASE_PATH;
  conf.partition_label = PARTITION_LABEL;
  conf.format_if_mount_failed = true;   // same behaviour as arduino-pico LittleFS.begin()
  conf.dont_mount = false;

  return esp_vfs_littlefs_register(&conf) == ESP_OK;
}

bool info(size_t& used_bytes, size_t& total_bytes) {
  return esp_littlefs_info(PARTITION_LABEL, &total_bytes, &used_bytes) == ESP_OK;
}

std::string path(const char* name) {
  std::string p(BASE_PATH);
  if(name == nullptr || name[0] == '\0')
    return p;
  if(name[0] != '/')
    p += '/';
  if(!(name[0] == '/' && name[1] == '\0'))
    p += name;
  return p;
}

bool exists(const char* name) {
  struct stat st;
  return stat(path(name).c_str(), &st) == 0;
}

}  // namespace FileSystem
