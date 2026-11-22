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
    ProjectResult newProject(const ProjectRequest& r) const override;
    ProjectResult updateProject(const ProjectRequest& r, bool dryRun) const override;
    std::vector<std::string> sliceArguments(const std::string& project, const std::string& output) const override;
    OutputLine parseOutputLine(const std::string& line, bool fromStderr) const override;
    std::optional<OutputSummary> readSummary(const std::string& output) const override;
    std::optional<Toolpaths> readToolpaths(const std::string& output, std::string& why) const override;
    std::vector<std::string> openArguments(const std::string& project) const override { return {project}; }
    std::vector<std::string> viewerArguments(const std::string& output) const override { return {"--gcodeviewer", output}; }
    std::optional<ProjectContents> readProject(const std::string& file, std::string& why) const override;
    bool bedProject(const std::string& project, int bed, const std::string& file, std::string& why) const override;
    bool projectRenamed(const std::string& file, const std::string& oldName, const std::string& newName,
                        std::string& why) const override;
};

} // namespace rc::slicer
