#pragma once

                // dahuacamera library export macros
                #ifdef DAHUACAMERA_EXPORTS
                #define DAHUACAMERA_API __attribute__((visibility("default")))
                #else
                #define DAHUACAMERA_API
                #endif
                