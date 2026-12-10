#pragma once

#include <esp_camera.h>
#include <memory>

struct CameraFbDeleter {
    void operator()(camera_fb_t* frame) const {
        if (frame != nullptr) {
            esp_camera_fb_return(frame);
        }
    }
};

inline std::unique_ptr<camera_fb_t, CameraFbDeleter> grabCameraFrame() {
    return std::unique_ptr<camera_fb_t, CameraFbDeleter>(esp_camera_fb_get());
}
