"""Conan recipe for SLAMForge visual SLAM and dense reconstruction."""

from conan import ConanFile
from conan.tools.cmake import CMake, CMakeToolchain, cmake_layout
from conan.tools.files import copy


class SLAMForgeConan(ConanFile):
    name = "slamforge"
    version = "3.2.0"
    description = "Monocular visual SLAM and dense reconstruction system"
    license = "GPL-3.0-only"
    url = "https://github.com/JackXing875/SLAMForge"
    topics = ("slam", "visual-odometry", "computer-vision", "robotics")

    settings = "os", "compiler", "build_type", "arch"
    options = {
        "build_tests": [True, False],
        "build_apps": [True, False],
    }
    default_options = {
        "build_tests": False,
        "build_apps": True,
    }

    requires = (
        "eigen/3.4.0",
        "opencv/4.8.0",
        "ceres-solver/2.2.0",
        "yaml-cpp/0.8.0",
    )

    def layout(self):
        cmake_layout(self)

    def generate(self):
        tc = CMakeToolchain(self)
        tc.variables["SLAMFORGE_BUILD_TESTS"] = self.options.build_tests
        tc.variables["SLAMFORGE_BUILD_APPS"] = self.options.build_apps
        tc.variables["SLAMFORGE_BUILD_PYBIND"] = False
        tc.variables["SLAMFORGE_BUILD_ROS2"] = False
        tc.generate()

    def build(self):
        cmake = CMake(self)
        cmake.configure()
        cmake.build()

    def package(self):
        cmake = CMake(self)
        cmake.install()
        copy(self, "LICENSE", src=self.source_folder, dst=self.package_folder)

    def package_info(self):
        self.cpp_info.libs = ["slamforge_core"]
        self.cpp_info.includedirs = ["include"]
