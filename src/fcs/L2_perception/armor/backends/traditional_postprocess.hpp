#pragma once

#include "L2_perception/armor/config.hpp"
#include "core/types.hpp"

#include <algorithm>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

namespace fcs::L2::traditional_detail {

struct ClassificationDebug {
    cv::Mat best_number_image;
    float best_confidence{0.0F};
};

// 分类阶段不得删除或重排 detections，否则后续候选会因默认 Invalid/0 置信度被提前淘汰。
template <typename ExtractNumber, typename ClassifyNumber>
ClassificationDebug classify_detections(
    const cv::Mat& input, std::vector<ArmorDetection>& detections,
    ExtractNumber&& extract_number, ClassifyNumber&& classify_number) {
    ClassificationDebug debug;

    for (auto& detection : detections) {
        cv::Mat number_image = extract_number(input, detection.corners, detection.type);
        if (number_image.empty()) {
            continue;
        }

        float confidence = 0.0F;
        const auto result = classify_number(number_image, confidence);
        if (result) {
            detection.name       = *result;
            detection.confidence = confidence;

            if (confidence > debug.best_confidence) {
                debug.best_confidence = confidence;
                debug.best_number_image = number_image;
            }
        } else {
            detection.name       = ArmorName::Invalid;
            detection.confidence = 0.0F;
        }
    }

    return debug;
}

[[nodiscard]] inline bool should_keep_detection(
    const ArmorDetection& detection, const ArmorTraditionalConfig& cfg) noexcept {
    if (detection.confidence < cfg.classifier_confidence_threshold) {
        return false;
    }

    if (detection.name == ArmorName::Invalid) {
        return false;
    }

    if (!cfg.classifier_enable_type_filtering) {
        return true;
    }

    if (detection.type == ArmorType::Large) {
        return detection.name != ArmorName::Outpost && detection.name != ArmorName::Two
            && detection.name != ArmorName::Sentry;
    }

    if (detection.type == ArmorType::Small) {
        return detection.name != ArmorName::One && detection.name != ArmorName::Base
            && detection.name != ArmorName::BaseLarge;
    }

    return true;
}

inline void filter_classified_detections(
    std::vector<ArmorDetection>& detections, const ArmorTraditionalConfig& cfg) {
    detections.erase(
        std::remove_if(
            detections.begin(), detections.end(),
            [&cfg](const ArmorDetection& detection) {
                return !should_keep_detection(detection, cfg);
            }),
        detections.end());
}

template <typename ExtractNumber, typename ClassifyNumber>
ClassificationDebug process_detections(
    const cv::Mat& input, std::vector<ArmorDetection>& detections,
    const ArmorTraditionalConfig& cfg, ExtractNumber&& extract_number,
    ClassifyNumber&& classify_number) {
    auto debug = classify_detections(
        input, detections, std::forward<ExtractNumber>(extract_number),
        std::forward<ClassifyNumber>(classify_number));
    filter_classified_detections(detections, cfg);
    return debug;
}

}  // namespace fcs::L2::traditional_detail
