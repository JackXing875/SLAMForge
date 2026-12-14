// =============================================================================
// OrbExtractor unit tests
// =============================================================================

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <vector>

#include "slamforge/features/orb_extractor.h"

using namespace slamforge;

namespace {

constexpr int kWidth = 640;
constexpr int kHeight = 480;

cv::Mat TexturedImage() {
    cv::Mat image(kHeight, kWidth, CV_8UC1);
    cv::RNG rng(7);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(image, image, cv::Size(5, 5), 1.5);
    return image;
}

OrbConfig TestConfig() {
    OrbConfig config;
    config.num_features = 500;
    return config;
}

}  // namespace

TEST(OrbExtractorTest, KeepsBudgetAcrossPyramidLevels) {
    const OrbConfig config = TestConfig();
    const features::OrbExtractor extractor(config);
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;

    const int count = extractor.Extract(TexturedImage(), keypoints, descriptors);

    ASSERT_GT(count, config.num_features / 2);
    EXPECT_LE(count, config.num_features);
    EXPECT_EQ(static_cast<size_t>(count), keypoints.size());
    EXPECT_EQ(descriptors.rows, count);
    EXPECT_EQ(descriptors.cols, 32);
    EXPECT_EQ(descriptors.type(), CV_8UC1);

    bool has_upper_level = false;
    for (const auto& kp : keypoints) {
        EXPECT_GE(kp.octave, 0);
        EXPECT_LT(kp.octave, config.num_levels);
        has_upper_level = has_upper_level || kp.octave > 0;
    }
    EXPECT_TRUE(has_upper_level);
}

TEST(OrbExtractorTest, DropsKeypointsNearTheBorder) {
    OrbConfig config = TestConfig();
    config.ini_threshold = 40;
    const features::OrbExtractor extractor(config);
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;

    ASSERT_GT(extractor.Extract(TexturedImage(), keypoints, descriptors), 0);

    // OpenCV rounds the margin on upper pyramid levels by a fraction of a pixel.
    const auto margin = static_cast<float>(config.ini_threshold - 1);
    for (const auto& kp : keypoints) {
        EXPECT_GE(kp.pt.x, margin);
        EXPECT_GE(kp.pt.y, margin);
        EXPECT_LE(kp.pt.x, static_cast<float>(kWidth) - margin);
        EXPECT_LE(kp.pt.y, static_cast<float>(kHeight) - margin);
    }
}

TEST(OrbExtractorTest, HonoursMask) {
    const features::OrbExtractor extractor(TestConfig());
    cv::Mat mask = cv::Mat::zeros(kHeight, kWidth, CV_8UC1);
    mask(cv::Rect(0, 0, kWidth / 2, kHeight)).setTo(255);
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;

    ASSERT_GT(extractor.Extract(TexturedImage(), keypoints, descriptors, mask), 0);

    // The mask is resized for every pyramid level, so allow a few pixels of bleed.
    constexpr float kMaxX = 0.5F * static_cast<float>(kWidth) + 8.0F;
    for (const auto& kp : keypoints) {
        EXPECT_LT(kp.pt.x, kMaxX);
    }
}

TEST(OrbExtractorTest, IsDeterministic) {
    const features::OrbExtractor extractor(TestConfig());
    const cv::Mat image = TexturedImage();
    std::vector<cv::KeyPoint> first_kps;
    std::vector<cv::KeyPoint> second_kps;
    cv::Mat first_desc;
    cv::Mat second_desc;

    extractor.Extract(image, first_kps, first_desc);
    extractor.Extract(image, second_kps, second_desc);

    ASSERT_EQ(first_kps.size(), second_kps.size());
    for (size_t i = 0; i < first_kps.size(); ++i) {
        EXPECT_EQ(first_kps[i].pt, second_kps[i].pt);
        EXPECT_EQ(first_kps[i].octave, second_kps[i].octave);
    }
    EXPECT_EQ(cv::norm(first_desc, second_desc, cv::NORM_HAMMING), 0.0);
}

TEST(OrbExtractorTest, UnusableImagesClearOutputs) {
    const features::OrbExtractor extractor(TestConfig());
    const std::vector<cv::Mat> images = {
        cv::Mat(),
        cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar(10, 20, 30)),
        cv::Mat(kHeight, kWidth, CV_8UC1, cv::Scalar(128)),
    };

    for (const auto& image : images) {
        std::vector<cv::KeyPoint> keypoints(3);
        cv::Mat descriptors = cv::Mat::ones(3, 32, CV_8UC1);

        EXPECT_EQ(extractor.Extract(image, keypoints, descriptors), 0);
        EXPECT_TRUE(keypoints.empty());
        EXPECT_TRUE(descriptors.empty());
    }
}
