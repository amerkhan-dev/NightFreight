#pragma once
#include "../core/world.hpp"
#include "raylib.h"

namespace nf {

// All sound is synthesised at start-up: there are no audio files.
class Audio {
public:
    void open();
    void close();
    void setMotor(float speed, float yawRate, bool running);
    void play(Event::Type type);
    void click();
    void toggleMute();
    bool muted() const { return muted_; }

private:
    AudioStream motor_{};
    Sound pickup_{}, bump_{}, spotted_{}, caught_{}, cleared_{}, drop_{}, shutter_{}, click_{};
    bool muted_ = false;
};

}  // namespace nf
