#ifndef VMT_VERSION_HPP
#define VMT_VERSION_HPP

// Package / library identity for Visual Marker Tracking (VMT).
// Algorithms are added in subsequent VMT-IMPL-A* slices; this header only
// establishes naming and linkage for the ROS-independent core library.

namespace vmt
{

constexpr const char * kPackageName = "vmt";
constexpr const char * kCoreLibraryName = "vmt_core";
constexpr const char * kDesignDocumentId = "VMT-DESIGN-001";

// Runtime version string for the core library (package.xml version).
const char * core_version_string();

}  // namespace vmt

#endif  // VMT_VERSION_HPP
