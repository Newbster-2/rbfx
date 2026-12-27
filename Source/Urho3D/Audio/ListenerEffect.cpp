// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Precompiled.h"

#include "Urho3D/Audio/ListenerEffect.h"

#include "Urho3D/Math/MathDefs.h"

#include <cmath>
#include <cstdlib>

#include "Urho3D/DebugNew.h"

namespace Urho3D
{

namespace
{
// Freeverb's delays (Jezar at Dreampoint, public domain), in samples at 44100 Hz.
constexpr unsigned COMB_DELAYS[] = {1116, 1188, 1277, 1356, 1422, 1491, 1557, 1617};
constexpr unsigned ALL_PASS_DELAYS[] = {556, 441, 341, 225};
constexpr unsigned RIGHT_SIDE_DELAY = 23;
constexpr float ALL_PASS_GAIN = 0.5f;
constexpr float DAMPING = 0.2f;          // high notes die away sooner, as from stone
constexpr float LOWEST_CUTOFF = 300.0f;  // Hz, each of the two low passes at muffle 1
constexpr float GLIDE_TIME = 0.05f;      // s
constexpr float MIN_ECHO_LENGTH = 0.1f;
constexpr float MAX_ECHO_LENGTH = 20.0f;

/// Content may hold anything: what is no number is `min` too.
float ClampAny(float value, float min, float max)
{
    return value > min ? Min(value, max) : min;
}

float Glide(float from, float to, float share)
{
    return Abs(to - from) < 0.001f ? to : from + (to - from) * share;
}
}

ListenerEffectMixer::ListenerEffectMixer(int mixRate, unsigned numChannels, unsigned maxSamples)
    : mixRate_(mixRate)
    , numChannels_(Min(numChannels, MAX_CHANNELS))
    , buffer_(maxSamples * numChannels_)
{
    const auto size = [&](unsigned delay, unsigned side)
    { return static_cast<unsigned>((delay + side * RIGHT_SIDE_DELAY) * static_cast<float>(mixRate) / 44100.0f) + 1; };
    for (unsigned side = 0; side < 2; ++side)
    {
        for (unsigned i = 0; i < NUM_COMBS; ++i)
            sides_[side].combs_[i].line_.resize(size(COMB_DELAYS[i], side));
        for (unsigned i = 0; i < NUM_ALL_PASSES; ++i)
            sides_[side].allPasses_[i].line_.resize(size(ALL_PASS_DELAYS[i], side));
    }
}

void ListenerEffectMixer::SetEffect(const ListenerEffect& effect)
{
    muffleTarget_ = ClampAny(effect.muffle_, 0.0f, 1.0f);
    echoTarget_ = ClampAny(effect.echo_, 0.0f, 1.0f);
    // Without an echo what still rings goes on as it was.
    if (effect.echo_ > 0.0f)
        echoLengthTarget_ = ClampAny(effect.echoLength_, MIN_ECHO_LENGTH, MAX_ECHO_LENGTH);
}

int* ListenerEffectMixer::Begin(unsigned samples)
{
    if (muffle_ == 0.0f && muffleTarget_ == 0.0f && echo_ == 0.0f && echoTarget_ == 0.0f && !rings_)
        return nullptr;
    ea::fill_n(buffer_.begin(), samples * numChannels_, 0);
    return buffer_.data();
}

void ListenerEffectMixer::End(int* dest, unsigned samples)
{
    const float share = 1.0f - std::exp(-static_cast<float>(samples) / (GLIDE_TIME * mixRate_));
    const float oldMuffle = muffle_;
    const float oldEcho = echo_;
    muffle_ = Glide(muffle_, muffleTarget_, share);
    echo_ = Glide(echo_, echoTarget_, share);
    echoLength_ = rings_ ? Glide(echoLength_, echoLengthTarget_, share) : echoLengthTarget_.load();

    int peak = 0;
    for (unsigned i = 0; i < samples * numChannels_; ++i)
        peak = Max(peak, std::abs(buffer_[i]));
    const bool feeds = peak > 0 && (oldEcho > 0.0f || echo_ > 0.0f);
    rings_ |= feeds;

    const bool muffles = oldMuffle > 0.0f || muffle_ > 0.0f;
    if (peak == 0 && !rings_)
    {
        bool still = true;
        for (const auto& stages : lowPass_)
            still &= Abs(stages[0]) < 1.0f && Abs(stages[1]) < 1.0f;
        if (!muffles || still)
        {
            memset(lowPass_, 0, sizeof(lowPass_));
            return;
        }
    }

    // The share of the way to its input a low pass goes each sample: all of it is no low pass at all.
    const float lowestPass = 1.0f - std::exp(-2.0f * M_PI * LOWEST_CUTOFF / mixRate_);
    float pass = std::pow(lowestPass, oldMuffle);
    const float passStep = (std::pow(lowestPass, muffle_) - pass) / samples;
    const float inputGain = rings_ ? TuneCombs() : 0.0f;
    float send = oldEcho * inputGain;
    const float sendStep = (echo_ - oldEcho) * inputGain / samples;

    // 5.1 has a front center and a low frequency channel in the middle: the reverb leaves both alone.
    const bool hasCenter = numChannels_ == 6;
    const float average = 1.0f / (hasCenter ? 4 : numChannels_);
    float wetPeak = 0.0f;
    const int* source = buffer_.data();
    for (unsigned i = 0; i < samples; ++i)
    {
        float wet[2]{};
        if (rings_)
        {
            float input = 0.0f;
            for (unsigned c = 0; c < numChannels_; ++c)
                if (!hasCenter || (c != 2 && c != 3))
                    input += source[c];
            input *= average * send;
            for (unsigned side = 0; side < 2; ++side)
            {
                wet[side] = sides_[side].Ring(input);
                wetPeak = Max(wetPeak, Abs(wet[side]));
            }
        }
        for (unsigned c = 0; c < numChannels_; ++c)
        {
            float value = static_cast<float>(source[c]);
            if (!hasCenter || (c != 2 && c != 3))
                value += wet[c % 2];
            if (muffles)
                for (float& stage : lowPass_[c])
                    value = stage += pass * (value - stage);
            dest[c] += static_cast<int>(value);
        }
        source += numChannels_;
        dest += numChannels_;
        pass += passStep;
        send += sendStep;
    }

    // Quiet for longer than its longest delay: nothing comes back. Endlessly small numbers would also be slow ones.
    quietSamples_ = feeds || wetPeak >= 1.0f ? 0 : quietSamples_ + samples;
    if (rings_ && quietSamples_ > static_cast<unsigned>(mixRate_ / 10))
        Silence();
}

float ListenerEffectMixer::Side::Ring(float input)
{
    float output = 0.0f;
    for (Comb& comb : combs_)
    {
        float& cell = comb.line_[comb.at_];
        output += cell;
        comb.damped_ = Lerp(cell, comb.damped_, DAMPING);
        cell = input + comb.damped_ * comb.feedback_;
        if (++comb.at_ == comb.line_.size())
            comb.at_ = 0;
    }
    for (AllPass& allPass : allPasses_)
    {
        float& cell = allPass.line_[allPass.at_];
        const float delayed = cell;
        cell = output + ALL_PASS_GAIN * delayed;
        output = delayed - ALL_PASS_GAIN * cell;
        if (++allPass.at_ == allPass.line_.size())
            allPass.at_ = 0;
    }
    return output;
}

float ListenerEffectMixer::TuneCombs()
{
    float power = 0.0f;
    for (Side& side : sides_)
    {
        power = 0.0f;
        for (Comb& comb : side.combs_)
        {
            comb.feedback_ = std::pow(10.0f, -3.0f * comb.line_.size() / (echoLength_ * mixRate_));
            power += 1.0f / (1.0f - comb.feedback_ * comb.feedback_);
        }
    }
    return 1.0f / std::sqrt(power);
}

void ListenerEffectMixer::Silence()
{
    for (Side& side : sides_)
    {
        for (Comb& comb : side.combs_)
        {
            ea::fill(comb.line_.begin(), comb.line_.end(), 0.0f);
            comb.damped_ = 0.0f;
        }
        for (AllPass& allPass : side.allPasses_)
            ea::fill(allPass.line_.begin(), allPass.line_.end(), 0.0f);
    }
    rings_ = false;
    quietSamples_ = 0;
}

}
