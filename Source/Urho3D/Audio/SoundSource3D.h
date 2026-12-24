// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include "Urho3D/Audio/SoundSource.h"

namespace Urho3D
{

class Audio;
class SoundListener;

/// A second way 3D sounds of a scene are heard (Audio::AddSoundRelay): what reaches a microphone is heard at its speaker too.
/// Only what a source itself sends there: nothing a speaker plays is taken again.
struct SoundRelay
{
    /// The only scene it takes sounds of and is heard in.
    const Scene* scene_{};
    /// The microphone, and how far it takes sounds from: they fade over the last fifth.
    Vector3 microphone_;
    float range_{};
    /// The speaker, and how far it is heard.
    Vector3 speaker_;
    float nearDistance_{};
    float farDistance_{};
    /// How loud the speaker is: 1 = as at the microphone.
    float gain_{1.0f};
    /// The sound types taken; empty: all.
    ea::vector<StringHash> types_;
};

/// %Sound source component with three-dimensional position.
class URHO3D_API SoundSource3D : public SoundSource
{
    URHO3D_OBJECT(SoundSource3D, SoundSource);

public:
    /// Construct.
    explicit SoundSource3D(Context* context);
    /// Register object factory.
    /// @nobind
    static void RegisterObject(Context* context);

    /// Visualize the component as debug geometry.
    void DrawDebugGeometry(DebugRenderer* debug, bool depthTest) override;
    /// Update sound source.
    void Update(float timeStep) override;

    /// Set attenuation parameters.
    void SetDistanceAttenuation(float nearDistance, float farDistance, float rolloffFactor);
    /// Set angle attenuation parameters.
    void SetAngleAttenuation(float innerAngle, float outerAngle);
    /// Set near distance. Inside this range sound will not be attenuated.
    /// @property
    void SetNearDistance(float distance);
    /// Set far distance. Outside this range sound will be completely attenuated.
    /// @property
    void SetFarDistance(float distance);
    /// Set inner angle in degrees. Inside this angle sound will not be attenuated.By default 360, meaning direction never has an effect.
    /// @property
    void SetInnerAngle(float angle);
    /// Set outer angle in degrees. Outside this angle sound will be completely attenuated. By default 360, meaning direction never has an effect.
    /// @property
    void SetOuterAngle(float angle);
    /// Set rolloff power factor, defines attenuation function shape.
    /// @property
    void SetRolloffFactor(float factor);
    /// Calculate attenuation and panning based on current position and listener position.
    void CalculateAttenuation();

    /// Return near distance.
    /// @property
    float GetNearDistance() const { return nearDistance_; }

    /// Return far distance.
    /// @property
    float GetFarDistance() const { return farDistance_; }

    /// Return inner angle in degrees.
    /// @property
    float GetInnerAngle() const { return innerAngle_; }

    /// Return outer angle in degrees.
    /// @property
    float GetOuterAngle() const { return outerAngle_; }

    /// Return rolloff power factor.
    /// @property{get_rolloffFactor}
    float RollAngleoffFactor() const { return rolloffFactor_; }

protected:
    /// Near distance.
    float nearDistance_;
    /// Far distance.
    float farDistance_;
    /// Inner angle for directional attenuation.
    float innerAngle_;
    /// Outer angle for directional attenuation.
    float outerAngle_;
    /// Rolloff power factor.
    float rolloffFactor_;
    /// Doppler strength: 0 off, 1 real.
    float dopplerFactor_{0.0f};

private:
    /// Return the enabled listener that hears a sound at a position; null if none does.
    SoundListener* FindListener(const Vector3& position) const;
    /// Return how much of the sound is left at a position, by distance and by the cone.
    float GetGainAt(const Vector3& position) const;
    /// Add what is heard by the Audio's relays to attenuation_, panning_ and reach_.
    void AddRelays();
    /// Set pitchScale_ from the change in distance to the listener CalculateAttenuation used.
    void UpdateDoppler(float timeStep);
    /// The listener and its distance from the last CalculateAttenuation (null: none heard).
    SoundListener* dopplerListener_{};
    float listenerDistance_{};
    /// The previous update's, and the smoothed closing speed (m/s, positive = approaching).
    SoundListener* lastDopplerListener_{};
    float lastListenerDistance_{};
    float closingSpeed_{};
    /// How much of what is heard comes straight from the source (1: no relay): only that is bent by doppler.
    float directShare_{1.0f};
};

}
