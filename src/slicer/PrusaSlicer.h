// [SLC-*] PrusaSlicer: project files are 3MF with Metadata/Slic3r_PE.config, output is G-code.
#pragma once

#include "slicer/Slicer.h"

namespace rc::slicer {

class PrusaSlicer : public Slicer {
public:
    std::string id() const override { return "prusa-slicer"; }
    std::string name() const override { return "PrusaSlicer"; }
    std::string projectExtension() const override { return "3mf"; }
    std::string outputExtension() const override { return "gcode"; }
    std::optional<TemplateInfo> templateInfo(const std::string& file, std::string& why) const override;
    Command defaultCommand() const override;
    std::string probeVersion(const Command& command, std::string& why) const override;
};

} // namespace rc::slicer
