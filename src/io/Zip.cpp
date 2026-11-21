#include "io/Zip.h"

#include <zip.h>

namespace rc::io {

bool readZipEntry(const std::string& zipPath, const std::string& entry, std::string& out) {
    int err = 0;
    zip_t* z = zip_open(zipPath.c_str(), ZIP_RDONLY, &err);
    if (!z) return false;
    bool ok = false;
    zip_stat_t st;
    if (zip_stat(z, entry.c_str(), 0, &st) == 0 && (st.valid & ZIP_STAT_SIZE)) {
        if (zip_file_t* f = zip_fopen(z, entry.c_str(), 0)) {
            out.resize(size_t(st.size));
            ok = zip_fread(f, out.data(), st.size) == zip_int64_t(st.size);
            zip_fclose(f);
        }
    }
    zip_close(z);
    return ok;
}

} // namespace rc::io
