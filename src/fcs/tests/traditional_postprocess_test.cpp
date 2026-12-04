#include "L2_perception/armor/backends/traditional_postprocess.hpp"

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace {

using fcs::ArmorDetection;
using fcs::ArmorName;
using fcs::ArmorType;
using fcs::L2::ArmorTraditionalConfig;
using fcs::L2::traditional_detail::classify_detections;
using fcs::L2::traditional_detail::filter_classified_detections;
using fcs::L2::traditional_detail::process_detections;
using ClassifyResult = std::expected<ArmorName, std::string>;

std::vector<ArmorDetection> make_detections(const std::vector<ArmorName>& names) {
    std::vector<ArmorDetection> detections;
    for (size_t i = 0; i < names.size(); ++i) {
        ArmorDetection detection;
        detection.name       = names[i];
        detection.confidence = 0.0F;
        detection.type       = ArmorType::Small;
        detections.push_back(detection);
    }
    return detections;
}

ArmorTraditionalConfig make_config() {
    ArmorTraditionalConfig config;
    config.classifier_confidence_threshold = 0.4;
    config.classifier_enable_type_filtering = false;
    return config;
}

TEST(TraditionalPostprocessTest, ClassifiesEveryCandidateBeforeAnyFiltering) {
    auto detections = make_detections({ArmorName::One, ArmorName::Two, ArmorName::Three});
    int extract_calls  = 0;
    int classify_calls = 0;

    process_detections(
        cv::Mat(), detections, make_config(),
        [&](const cv::Mat&, const std::array<cv::Point2f, 4>&, ArmorType) {
            ++extract_calls;
            return cv::Mat(28, 28, CV_8UC1, cv::Scalar{255});
        },
        [&](const cv::Mat&, float& confidence) -> ClassifyResult {
            const size_t index = static_cast<size_t>(classify_calls);
            ++classify_calls;
            confidence = index == 0 ? 0.1F : 0.9F;
            return index == 0 ? ArmorName::Invalid : ArmorName::Three;
        });

    EXPECT_EQ(extract_calls, 3);
    EXPECT_EQ(classify_calls, 3);
    ASSERT_EQ(detections.size(), 2U);
    EXPECT_EQ(detections[0].name, ArmorName::Three);
    EXPECT_EQ(detections[0].confidence, 0.9F);
    EXPECT_EQ(detections[1].name, ArmorName::Three);
    EXPECT_EQ(detections[1].confidence, 0.9F);
}

TEST(TraditionalPostprocessTest, FailedClassificationOnlyRejectsItsOwnCandidate) {
    auto detections = make_detections({ArmorName::One, ArmorName::Two, ArmorName::Three});
    int classify_calls = 0;

    classify_detections(
        cv::Mat(), detections,
        [](const cv::Mat&, const std::array<cv::Point2f, 4>&, ArmorType) {
            return cv::Mat(28, 28, CV_8UC1, cv::Scalar{255});
        },
        [&](const cv::Mat&, float& confidence) -> ClassifyResult {
            const int index = classify_calls++;
            if (index == 1) {
                return std::unexpected(std::string{"fake classification failure"});
            }
            confidence = 0.9F;
            return ArmorName::Five;
        });

    EXPECT_EQ(classify_calls, 3);
    EXPECT_EQ(detections[1].name, ArmorName::Invalid);
    EXPECT_FLOAT_EQ(detections[1].confidence, 0.0F);
    EXPECT_EQ(detections[0].name, ArmorName::Five);
    EXPECT_EQ(detections[2].name, ArmorName::Five);
}

TEST(TraditionalPostprocessTest, EmptyNumberImageLeavesCandidateInvalid) {
    auto detections = make_detections({ArmorName::Invalid, ArmorName::Invalid});
    int classify_calls = 0;

    classify_detections(
        cv::Mat(), detections,
        [](const cv::Mat&, const std::array<cv::Point2f, 4>&, ArmorType) { return cv::Mat{}; },
        [&](const cv::Mat&, float&) -> ClassifyResult {
            ++classify_calls;
            return ArmorName::One;
        });

    EXPECT_EQ(classify_calls, 0);
    for (const auto& detection : detections) {
        EXPECT_EQ(detection.name, ArmorName::Invalid);
        EXPECT_FLOAT_EQ(detection.confidence, 0.0F);
    }
}

TEST(TraditionalPostprocessTest, TypeFilteringRunsOnlyAfterClassification) {
    auto detections = make_detections({ArmorName::One, ArmorName::Five, ArmorName::Three});
    for (auto& detection : detections) {
        detection.type       = ArmorType::Small;
        detection.confidence = 0.9F;
    }

    auto config = make_config();
    config.classifier_enable_type_filtering = true;
    filter_classified_detections(detections, config);

    ASSERT_EQ(detections.size(), 2U);
    EXPECT_EQ(detections[0].name, ArmorName::Five);
    EXPECT_EQ(detections[1].name, ArmorName::Three);
}

TEST(TraditionalPostprocessTest, EmptyAndAllRejectedCollectionsAreHandled) {
    std::vector<ArmorDetection> empty;
    filter_classified_detections(empty, make_config());
    EXPECT_TRUE(empty.empty());

    auto all_invalid = make_detections({ArmorName::Invalid, ArmorName::Invalid});
    filter_classified_detections(all_invalid, make_config());
    EXPECT_TRUE(all_invalid.empty());
}

}  // namespace
