// Renders the synthetic room loop used by the accuracy gate.
//
// A camera walks one full circle inside a textured box room and looks outward,
// so every frame sees textured walls with parallax and the end of the loop
// revisits the start.  The output is an image sequence with exact ground truth:
//
//   <out>/images/000000.png ...   640x480 color frames
//   <out>/times.txt               one timestamp per frame, in seconds
//   <out>/groundtruth.txt         camera poses Twc in TUM format
//
// Textures are generated with integer arithmetic from std::mt19937, whose
// output the C++ standard fixes, so the images do not depend on the standard
// library or on OpenCV's drawing and resizing code.
//
// Usage: slamforge_render_room <out_dir> [frames=180] [fps=30]

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr int kWidth = 640;
constexpr int kHeight = 480;
constexpr double kFx = 500.0;
constexpr double kFy = 500.0;
constexpr double kCx = 320.0;
constexpr double kCy = 240.0;
constexpr int kTextureSize = 1024;   // texels; a power of two so the noise tiles
constexpr double kLoopRadius = 1.6;  // meters
constexpr double kPi = 3.14159265358979323846;

/// A textured rectangle: origin + a * u_axis + b * v_axis for a, b in [0, 1].
struct Plane {
    cv::Vec3d origin;
    cv::Vec3d u_axis;
    cv::Vec3d v_axis;
    int texture;
};

size_t GridIndex(int x, int y, int columns) {
    return static_cast<size_t>(y) * static_cast<size_t>(columns) + static_cast<size_t>(x);
}

/// Tileable value noise plus random discs and boxes, all in integers.
cv::Mat MakeTexture(std::uint32_t seed) {
    std::mt19937 rng(seed);
    const auto uniform = [&rng](int lo, int hi) {
        return lo + static_cast<int>(rng() % static_cast<std::uint32_t>(hi - lo + 1));
    };

    constexpr int n = kTextureSize;
    std::vector<int> acc(GridIndex(0, n, n), 0);
    for (int octave = 0; octave < 5; ++octave) {
        const int cells = 8 << octave;
        const int cell = n / cells;
        const int weight = 16 >> octave;
        std::vector<int> grid(GridIndex(0, cells, cells));
        for (int& value : grid)
            value = uniform(0, 255);
        const auto at = [&](int gx, int gy) {
            return grid[GridIndex(gx % cells, gy % cells, cells)];
        };
        for (int y = 0; y < n; ++y) {
            const int gy = y / cell;
            const int fy = y % cell;
            for (int x = 0; x < n; ++x) {
                const int gx = x / cell;
                const int fx = x % cell;
                const int top = at(gx, gy) * (cell - fx) + at(gx + 1, gy) * fx;
                const int bottom = at(gx, gy + 1) * (cell - fx) + at(gx + 1, gy + 1) * fx;
                acc[GridIndex(x, y, n)] +=
                    weight * ((top * (cell - fy) + bottom * fy) / (cell * cell));
            }
        }
    }
    const auto [lo, hi] = std::minmax_element(acc.begin(), acc.end());
    const int range = std::max(1, *hi - *lo);
    cv::Mat gray(n, n, CV_8U);
    for (int y = 0; y < n; ++y) {
        for (int x = 0; x < n; ++x) {
            gray.at<std::uint8_t>(y, x) =
                static_cast<std::uint8_t>((acc[GridIndex(x, y, n)] - *lo) * 255 / range);
        }
    }

    const auto wrap = [](int v) { return ((v % n) + n) % n; };
    for (int i = 0; i < 900; ++i) {
        const int px = uniform(0, n - 1);
        const int py = uniform(0, n - 1);
        const int a = uniform(4, 28);
        const auto shade = static_cast<std::uint8_t>(uniform(0, 255));
        if (i % 2 == 0) {
            for (int dy = -a; dy <= a; ++dy) {
                for (int dx = -a; dx <= a; ++dx) {
                    if (dx * dx + dy * dy <= a * a) {
                        gray.at<std::uint8_t>(wrap(py + dy), wrap(px + dx)) = shade;
                    }
                }
            }
        } else {
            const int b = uniform(4, 28);
            for (int dy = 0; dy < b; ++dy) {
                for (int dx = 0; dx < a; ++dx) {
                    gray.at<std::uint8_t>(wrap(py + dy), wrap(px + dx)) = shade;
                }
            }
        }
    }

    // A slight per-channel tint keeps the frames in color.
    cv::Mat color(n, n, CV_8UC3);
    for (int y = 0; y < n; ++y) {
        for (int x = 0; x < n; ++x) {
            const int g = gray.at<std::uint8_t>(y, x);
            color.at<cv::Vec3b>(y, x) = cv::Vec3b(static_cast<std::uint8_t>(g),
                                                  static_cast<std::uint8_t>(std::min(255, g + 30)),
                                                  static_cast<std::uint8_t>(std::min(255, g + 60)));
        }
    }
    return color;
}

/// Per-plane constants hoisted out of the per-pixel loop.
struct PreparedPlane {
    cv::Vec3d origin, u_axis, v_axis, normal;
    double inv_u2, inv_v2;    // 1 / |u|^2, 1 / |v|^2
    double u_tiles, v_tiles;  // texture repeats along u and v
    const cv::Mat* texture;
};

cv::Vec3d SampleTexture(const cv::Mat& tex, double a, double b, double u_tiles, double v_tiles) {
    // The textures tile seamlessly, so neighbors wrap around the edges.
    const double tu = std::fmod(a * u_tiles, 1.0) * tex.cols;
    const double tv = std::fmod(b * v_tiles, 1.0) * tex.rows;
    const int x0 = std::min(static_cast<int>(tu), tex.cols - 1);
    const int y0 = std::min(static_cast<int>(tv), tex.rows - 1);
    const int x1 = (x0 + 1) % tex.cols;
    const int y1 = (y0 + 1) % tex.rows;
    const double wx = tu - x0;
    const double wy = tv - y0;
    const cv::Vec3b& c00 = tex.at<cv::Vec3b>(y0, x0);
    const cv::Vec3b& c01 = tex.at<cv::Vec3b>(y0, x1);
    const cv::Vec3b& c10 = tex.at<cv::Vec3b>(y1, x0);
    const cv::Vec3b& c11 = tex.at<cv::Vec3b>(y1, x1);
    cv::Vec3d out;
    for (int ch = 0; ch < 3; ++ch) {
        out[ch] = (1 - wx) * (1 - wy) * c00[ch] + wx * (1 - wy) * c01[ch] +
                  (1 - wx) * wy * c10[ch] + wx * wy * c11[ch];
    }
    return out;
}

cv::Vec3d Trace(const std::vector<PreparedPlane>& planes, const cv::Vec3d& center,
                const cv::Vec3d& ray) {
    double best_t = 1e18;
    cv::Vec3d color(0, 0, 0);
    for (const PreparedPlane& p : planes) {
        const double denom = p.normal.dot(ray);
        if (std::abs(denom) < 1e-12)
            continue;
        const double t = p.normal.dot(p.origin - center) / denom;
        if (t <= 1e-6 || t >= best_t)
            continue;
        const cv::Vec3d hit = center + t * ray - p.origin;
        const double a = hit.dot(p.u_axis) * p.inv_u2;
        const double b = hit.dot(p.v_axis) * p.inv_v2;
        if (a < 0 || a > 1 || b < 0 || b > 1)
            continue;
        best_t = t;
        color = SampleTexture(*p.texture, a, b, p.u_tiles, p.v_tiles);
    }
    return color;
}

/// Renders one frame with 2x2 supersampling, splitting rows across threads.
void RenderFrame(const std::vector<PreparedPlane>& planes, const cv::Vec3d& center,
                 const cv::Matx33d& Rwc, cv::Mat& image) {
    constexpr std::array<double, 2> kOffsets = {-0.25, 0.25};
    const auto render_rows = [&](int row_begin, int row_end) {
        for (int v = row_begin; v < row_end; ++v) {
            for (int u = 0; u < kWidth; ++u) {
                cv::Vec3d sum(0, 0, 0);
                for (const double dv : kOffsets) {
                    for (const double du : kOffsets) {
                        const cv::Vec3d ray_c((u + du - kCx) / kFx, (v + dv - kCy) / kFy, 1.0);
                        sum += Trace(planes, center, Rwc * ray_c);
                    }
                }
                cv::Vec3b& pixel = image.at<cv::Vec3b>(v, u);
                for (int ch = 0; ch < 3; ++ch) {
                    pixel[ch] =
                        static_cast<std::uint8_t>(std::clamp(std::lround(sum[ch] / 4.0), 0L, 255L));
                }
            }
        }
    };
    const int workers = static_cast<int>(std::clamp(std::thread::hardware_concurrency(), 1U, 16U));
    std::vector<std::thread> threads;
    threads.reserve(static_cast<size_t>(workers));
    for (int w = 0; w < workers; ++w) {
        threads.emplace_back(render_rows, kHeight * w / workers, kHeight * (w + 1) / workers);
    }
    for (std::thread& thread : threads)
        thread.join();
}

/// Quaternion (x, y, z, w) of a rotation matrix.
cv::Vec4d ToQuaternion(const cv::Matx33d& R) {
    const double trace = R(0, 0) + R(1, 1) + R(2, 2);
    if (trace > 0) {
        const double s = std::sqrt(trace + 1.0) * 2;
        return {(R(2, 1) - R(1, 2)) / s, (R(0, 2) - R(2, 0)) / s, (R(1, 0) - R(0, 1)) / s,
                0.25 * s};
    }
    if (R(0, 0) > R(1, 1) && R(0, 0) > R(2, 2)) {
        const double s = std::sqrt(1.0 + R(0, 0) - R(1, 1) - R(2, 2)) * 2;
        return {0.25 * s, (R(0, 1) + R(1, 0)) / s, (R(0, 2) + R(2, 0)) / s,
                (R(2, 1) - R(1, 2)) / s};
    }
    if (R(1, 1) > R(2, 2)) {
        const double s = std::sqrt(1.0 + R(1, 1) - R(0, 0) - R(2, 2)) * 2;
        return {(R(0, 1) + R(1, 0)) / s, 0.25 * s, (R(1, 2) + R(2, 1)) / s,
                (R(0, 2) - R(2, 0)) / s};
    }
    const double s = std::sqrt(1.0 + R(2, 2) - R(0, 0) - R(1, 1)) * 2;
    return {(R(0, 2) + R(2, 0)) / s, (R(1, 2) + R(2, 1)) / s, 0.25 * s, (R(1, 0) - R(0, 1)) / s};
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2 || argc > 4) {
        std::fprintf(stderr, "usage: %s <out_dir> [frames=180] [fps=30]\n", argv[0]);
        return 2;
    }
    try {
        const std::filesystem::path out = argv[1];
        const int frames = argc > 2 ? std::stoi(argv[2]) : 180;
        const double fps = argc > 3 ? std::stod(argv[3]) : 30.0;
        if (frames < 2 || fps <= 0) {
            std::fprintf(stderr, "frames must be at least 2 and fps positive\n");
            return 2;
        }
        std::filesystem::create_directories(out / "images");

        // Room [-5, 5] x [-5, 5] on the ground (x, z) and y in [-1.5, 2.5], y down.
        const std::vector<Plane> planes = {
            {{-5, -1.5, 5}, {10, 0, 0}, {0, 4, 0}, 0},        // front wall, z = +5
            {{5, -1.5, -5}, {-10, 0, 0}, {0, 4, 0}, 1},       // back wall, z = -5
            {{-5, -1.5, -5}, {0, 0, 10}, {0, 4, 0}, 2},       // left wall, x = -5
            {{5, -1.5, 5}, {0, 0, -10}, {0, 4, 0}, 3},        // right wall, x = +5
            {{-5, 2.5, -5}, {10, 0, 0}, {0, 0, 10}, 4},       // floor, y = +2.5
            {{-5, -1.5, -5}, {10, 0, 0}, {0, 0, 10}, 5},      // ceiling, y = -1.5
            {{-1.0, 0.5, 2.0}, {1.5, 0, 0}, {0, 2.0, 0}, 6},  // free-standing panels
            {{1.2, -0.5, -2.5}, {1.2, 0, 0}, {0, 3.0, 0}, 7},
        };
        std::vector<cv::Mat> textures;
        for (std::uint32_t i = 0; i < 8; ++i)
            textures.push_back(MakeTexture(1000 + i));

        std::vector<PreparedPlane> prepared;
        for (const Plane& p : planes) {
            const double u_len = cv::norm(p.u_axis);
            const double v_len = cv::norm(p.v_axis);
            const double tile = std::max(u_len, v_len) / 3.0;  // three repeats on the long side
            prepared.push_back({p.origin, p.u_axis, p.v_axis, p.u_axis.cross(p.v_axis),
                                1.0 / (u_len * u_len), 1.0 / (v_len * v_len), u_len / tile,
                                v_len / tile, &textures[static_cast<size_t>(p.texture)]});
        }

        std::ofstream times(out / "times.txt");
        std::ofstream groundtruth(out / "groundtruth.txt");
        times << std::fixed << std::setprecision(6);
        groundtruth << std::fixed << std::setprecision(6)
                    << "# timestamp tx ty tz qx qy qz qw (camera to world)\n";
        cv::Mat image(kHeight, kWidth, CV_8UC3);
        for (int f = 0; f < frames; ++f) {
            // One full loop; the camera looks outward and slightly ahead, with a gentle
            // vertical bob so the motion is not planar.
            const double phase = 2.0 * kPi * f / frames;
            const cv::Vec3d center(kLoopRadius * std::cos(phase), 0.15 * std::sin(3 * phase),
                                   kLoopRadius * std::sin(phase));
            const double yaw = phase + 0.9;
            const cv::Vec3d forward(std::cos(yaw), 0.0, std::sin(yaw));
            const cv::Vec3d down(0, 1, 0);
            const cv::Vec3d right = down.cross(forward);
            const cv::Matx33d Rwc(right[0], down[0], forward[0], right[1], down[1], forward[1],
                                  right[2], down[2], forward[2]);
            RenderFrame(prepared, center, Rwc, image);

            char name[32];
            std::snprintf(name, sizeof(name), "%06d.png", f);
            if (!cv::imwrite((out / "images" / name).string(), image)) {
                std::fprintf(stderr, "failed to write %s\n", name);
                return 1;
            }
            const double stamp = f / fps;
            const cv::Vec4d q = ToQuaternion(Rwc);
            times << stamp << "\n";
            groundtruth << stamp << " " << center[0] << " " << center[1] << " " << center[2] << " "
                        << q[0] << " " << q[1] << " " << q[2] << " " << q[3] << "\n";
        }
        std::printf("Rendered %d frames to %s\n", frames, out.string().c_str());
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
    return 0;
}
