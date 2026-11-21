// Small helpers for zip archives (3MF files are zips).
#pragma once

#include <string>

namespace rc::io {

// Reads one file from a zip archive; false when it is not there or the file is not a zip.
bool readZipEntry(const std::string& zipPath, const std::string& entry, std::string& out);

} // namespace rc::io
