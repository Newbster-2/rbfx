// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Urho3D.h"

#include <EASTL/vector.h>

#include <atomic>

namespace Urho3D
{

/// What a listener's surroundings do to the 3D sounds it hears.
struct ListenerEffect
{
    /// 0: clear, 1: only the lowest is left (under water).
    float muffle_{};
    /// How much rings: 0 none, 1 as much as the sounds themselves.
    float echo_{};
    /// Seconds until what rings is 60 dB quieter.
    float echoLength_{1.5f};
};

/// Mixes what one listener hears through its ListenerEffect: a reverb, then a low pass over both. Used by Audio.
class URHO3D_API ListenerEffectMixer
{
public:
    /// Construct. maxSamples: the most one Begin asks for.
    ListenerEffectMixer(int mixRate, unsigned numChannels, unsigned maxSamples);

    /// Set what to glide to. Any thread.
    void SetEffect(const ListenerEffect& effect);
    /// Return the cleared buffer to mix the listener's sounds into, or null if there is nothing to do: mix them straight into the output.
    int* Begin(unsigned samples);
    /// Add what was mixed into Begin's buffer to the output.
    void End(int* dest, unsigned samples);

private:
    struct Comb
    {
        ea::vector<float> line_;
        unsigned at_{};
        float damped_{};
        float feedback_{};
    };
    struct AllPass
    {
        ea::vector<float> line_;
        unsigned at_{};
    };
    static constexpr unsigned NUM_COMBS = 8;
    static constexpr unsigned NUM_ALL_PASSES = 4;
    static constexpr unsigned MAX_CHANNELS = 6;
    struct Side
    {
        Comb combs_[NUM_COMBS];
        AllPass allPasses_[NUM_ALL_PASSES];
        float Ring(float input);
    };

    /// Set the combs' feedback for echoLength_ and return the input gain at which noise rings as loud as it is.
    float TuneCombs();
    /// Forget what rings.
    void Silence();

    const int mixRate_;
    const unsigned numChannels_;
    ea::vector<int> buffer_;
    Side sides_[2];
    float lowPass_[MAX_CHANNELS][2]{};

    /// What SetEffect gave; the mixing thread glides to it.
    std::atomic<float> muffleTarget_{0.0f};
    std::atomic<float> echoTarget_{0.0f};
    std::atomic<float> echoLengthTarget_{1.5f};
    float muffle_{};
    float echo_{};
    float echoLength_{1.5f};
    /// Something is in the reverb.
    bool rings_{};
    /// Samples since anything went in or came out of it.
    unsigned quietSamples_{};
};

}
