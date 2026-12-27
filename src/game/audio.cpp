#include "audio.hpp"

#include <atomic>
#include <initializer_list>
#include <vector>

namespace nf {
namespace {

constexpr int kRate = 44100;

// Written by the game thread, read by the audio callback.
std::atomic<float> motorPitch{60}, motorGain{0};

void motorCallback(void* buffer, unsigned int frames) {
    static float phase = 0, pitch = 60, gain = 0;
    auto* out = static_cast<float*>(buffer);
    for (unsigned i = 0; i < frames; ++i) {
        // Glide to the targets, or each game frame would be heard as a click.
        pitch += (motorPitch.load(std::memory_order_relaxed) - pitch) * 0.0006f;
        gain += (motorGain.load(std::memory_order_relaxed) - gain) * 0.0006f;
        phase += pitch / kRate;
        if (phase >= 4) phase -= 4;
        const float a = 2 * kPi * phase;
        out[i] = gain * (0.55f * std::sin(a) + 0.25f * std::sin(2 * a + 0.4f) + 0.12f * std::sin(3 * a) +
                         0.10f * std::sin(a * 5.25f));
    }
}

struct Note { float start, length, from, to, gain, noise; };

Sound render(std::initializer_list<Note> notes) {
    float total = 0;
    for (const Note& n : notes) total = std::max(total, n.start + n.length);
    std::vector<short> pcm(size_t(total * kRate) + 1);
    std::vector<float> mixed(pcm.size());
    unsigned seed = 1;
    for (const Note& n : notes) {
        float phase = 0, low = 0;
        const int count = int(n.length * kRate);
        for (int i = 0; i < count; ++i) {
            const float t = float(i) / count;
            phase += (n.from + (n.to - n.from) * t) / kRate;
            seed = seed * 1664525u + 1013904223u;
            low += (float(seed >> 16) / 32768.f - 1 - low) * 0.15f;
            const float tone = std::sin(2 * kPi * phase) + 0.25f * std::sin(6 * kPi * phase);
            const float envelope = std::min(1.f, i / 180.f) * (1 - t) * (1 - t);
            mixed[size_t(n.start * kRate) + i] += (tone * (1 - n.noise) + low * 3 * n.noise) * envelope * n.gain;
        }
    }
    for (size_t i = 0; i < pcm.size(); ++i) pcm[i] = short(std::clamp(mixed[i], -1.f, 1.f) * 32000);
    Wave w{(unsigned)pcm.size(), kRate, 16, 1, pcm.data()};
    return LoadSoundFromWave(w);
}

}  // namespace

void Audio::open() {
    InitAudioDevice();
    pickup_ = render({{0, .12f, 520, 540, .35f, 0}, {.07f, .22f, 780, 790, .35f, 0}});
    bump_ = render({{0, .22f, 110, 50, .8f, .5f}});
    spotted_ = render({{0, .11f, 880, 860, .4f, 0}, {.13f, .22f, 1170, 1150, .4f, 0}});
    caught_ = render({{0, .3f, 330, 300, .4f, 0}, {.18f, .35f, 247, 220, .4f, 0}, {.38f, .7f, 165, 120, .5f, .1f}});
    cleared_ = render({{0, .18f, 523, 523, .3f, 0}, {.1f, .18f, 659, 659, .3f, 0}, {.2f, .2f, 784, 784, .3f, 0}, {.3f, .6f, 1047, 1047, .35f, 0}});
    drop_ = render({{0, .14f, 180, 80, .7f, .4f}, {.07f, .12f, 140, 70, .5f, .5f}});
    shutter_ = render({{0, .32f, 95, 70, .16f, .8f}});
    click_ = render({{0, .05f, 640, 600, .3f, 0}});
    motor_ = LoadAudioStream(kRate, 32, 1);
    SetAudioStreamCallback(motor_, motorCallback);
    PlayAudioStream(motor_);
}

void Audio::close() {
    UnloadAudioStream(motor_);
    for (Sound* s : {&pickup_, &bump_, &spotted_, &caught_, &cleared_, &drop_, &shutter_, &click_}) UnloadSound(*s);
    CloseAudioDevice();
}

void Audio::setMotor(float speed, float yawRate, bool running) {
    const float effort = std::abs(speed) + std::abs(yawRate) * 0.12f;
    motorPitch = 58 + effort * 24;
    motorGain = running ? std::min(0.11f, effort * 0.045f) : 0.f;
}

void Audio::play(Event::Type type) {
    switch (type) {
    case Event::Type::Pickup: PlaySound(pickup_); break;
    case Event::Type::Bump: PlaySound(bump_); break;
    case Event::Type::Spotted: PlaySound(spotted_); break;
    case Event::Type::Caught: PlaySound(caught_); break;
    case Event::Type::Cleared: PlaySound(cleared_); break;
    case Event::Type::PalletDropped: PlaySound(drop_); break;
    case Event::Type::Shutter: if (!IsSoundPlaying(shutter_)) PlaySound(shutter_); break;
    case Event::Type::PalletGone: break;
    }
}

void Audio::click() { PlaySound(click_); }

void Audio::toggleMute() {
    muted_ = !muted_;
    SetMasterVolume(muted_ ? 0.f : 1.f);
}

}  // namespace nf
