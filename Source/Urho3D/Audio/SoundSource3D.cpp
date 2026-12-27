// Copyright (c) 2008-2022 the Urho3D project.
// Copyright (c) 2022-2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#include "Urho3D/Precompiled.h"

#include "Urho3D/Audio/Audio.h"
#include "Urho3D/Audio/Sound.h"
#include "Urho3D/Audio/SoundListener.h"
#include "Urho3D/Audio/SoundSource3D.h"
#include "Urho3D/Core/Context.h"
#include "Urho3D/Graphics/DebugRenderer.h"
#include "Urho3D/Scene/Node.h"
#include "Urho3D/Scene/Scene.h"

namespace Urho3D
{

static const float DEFAULT_NEARDISTANCE = 0.0f;
static const float DEFAULT_FARDISTANCE = 100.0f;
static const float DEFAULT_ROLLOFF = 2.0f;
static const float DEFAULT_ANGLE = 360.0f;
static const float MIN_ROLLOFF = 0.1f;
static const Color INNER_COLOR(1.0f, 0.5f, 1.0f);
static const Color OUTER_COLOR(1.0f, 0.0f, 1.0f);

static float DistanceGain(float distance, float nearDistance, float farDistance, float rolloff)
{
    const float interval = farDistance - nearDistance;
    if (interval > 0.0f)
        return powf(1.0f - Clamp(distance - nearDistance, 0.0f, interval) / interval, rolloff);
    return distance <= nearDistance ? 1.0f : 0.0f;
}

SoundSource3D::SoundSource3D(Context* context) :
    SoundSource(context),
    nearDistance_(DEFAULT_NEARDISTANCE),
    farDistance_(DEFAULT_FARDISTANCE),
    innerAngle_(DEFAULT_ANGLE),
    outerAngle_(DEFAULT_ANGLE),
    rolloffFactor_(DEFAULT_ROLLOFF)
{
    // Start from zero volume until attenuation properly calculated
    attenuation_ = 0.0f;
}

void SoundSource3D::RegisterObject(Context* context)
{
    context->AddFactoryReflection<SoundSource3D>(Category_Audio);

    URHO3D_COPY_BASE_ATTRIBUTES(SoundSource);
    // Remove Attenuation and Panning as attribute as they are constantly being updated
    URHO3D_REMOVE_ATTRIBUTE("Attenuation");
    URHO3D_REMOVE_ATTRIBUTE("Panning");
    URHO3D_ATTRIBUTE("Near Distance", float, nearDistance_, DEFAULT_NEARDISTANCE, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Far Distance", float, farDistance_, DEFAULT_FARDISTANCE, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Inner Angle", float, innerAngle_, DEFAULT_ANGLE, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Outer Angle", float, outerAngle_, DEFAULT_ANGLE, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Rolloff Factor", float, rolloffFactor_, DEFAULT_ROLLOFF, AM_DEFAULT);
    URHO3D_ATTRIBUTE("Doppler Factor", float, dopplerFactor_, 0.0f, AM_DEFAULT);
}

void SoundSource3D::DrawDebugGeometry(DebugRenderer* debug, bool depthTest)
{
    if (!debug || !node_ || !IsEnabledEffective())
        return;

    const Matrix3x4& worldTransform = node_->GetWorldTransform();
    Vector3 worldPosition = worldTransform.Translation();
    Quaternion worldRotation = worldTransform.Rotation();

    // Draw cones for directional sounds, or spheres for non-directional
    if (innerAngle_ < DEFAULT_ANGLE && outerAngle_ > 0.0f)
    {
        const Quaternion rotation = worldRotation * Quaternion(Vector3::UP, Vector3::FORWARD);
        debug->AddSphereSector(Sphere(worldPosition, nearDistance_), rotation, innerAngle_, false, INNER_COLOR, depthTest);
        debug->AddSphereSector(Sphere(worldPosition, nearDistance_), rotation, outerAngle_, false, OUTER_COLOR, depthTest);
        debug->AddSphereSector(Sphere(worldPosition, farDistance_), rotation, innerAngle_, true, INNER_COLOR, depthTest);
        debug->AddSphereSector(Sphere(worldPosition, farDistance_), rotation, outerAngle_, true, OUTER_COLOR, depthTest);
    }
    else
    {
        debug->AddSphere(Sphere(worldPosition, nearDistance_), INNER_COLOR, depthTest);
        debug->AddSphere(Sphere(worldPosition, farDistance_), OUTER_COLOR, depthTest);
    }
}

void SoundSource3D::Update(float timeStep)
{
    CalculateAttenuation();
    UpdateDoppler(timeStep);
    SoundSource::Update(timeStep);
}

void SoundSource3D::UpdateDoppler(float timeStep)
{
    static constexpr float SPEED_OF_SOUND = 343.0f;
    static constexpr float TELEPORT_SPEED = 200.0f;
    Scene* scene = GetScene();
    const float sceneStep = timeStep * (GetIgnoreSceneTimeScale() ? 1.0f : scene ? scene->GetEffectiveTimeScale() : 0.0f);
    const bool same = dopplerListener_ && dopplerListener_ == lastDopplerListener_;
    const float distance = listenerDistance_;
    const float previous = lastListenerDistance_;
    lastDopplerListener_ = dopplerListener_;
    lastListenerDistance_ = distance;
    if (dopplerFactor_ <= 0.0f || !same)
    {
        closingSpeed_ = 0.0f;
        pitchScale_ = 1.0f;
        return;
    }
    if (sceneStep <= M_EPSILON)
        return;  // paused: keep the pitch
    const float closing = (previous - distance) / sceneStep;
    if (Abs(closing) > TELEPORT_SPEED)
    {
        closingSpeed_ = 0.0f;
        pitchScale_ = 1.0f;
        return;
    }
    closingSpeed_ += (closing - closingSpeed_) * Min(sceneStep * 10.0f, 1.0f);
    pitchScale_ = Clamp(SPEED_OF_SOUND / (SPEED_OF_SOUND - closingSpeed_ * dopplerFactor_ * directShare_), 0.5f, 2.0f);
}

void SoundSource3D::SetDistanceAttenuation(float nearDistance, float farDistance, float rolloffFactor)
{
    nearDistance_ = Max(nearDistance, 0.0f);
    farDistance_ = Max(farDistance, 0.0f);
    rolloffFactor_ = Max(rolloffFactor, MIN_ROLLOFF);
}

void SoundSource3D::SetAngleAttenuation(float innerAngle, float outerAngle)
{
    innerAngle_ = Clamp(innerAngle, 0.0f, DEFAULT_ANGLE);
    outerAngle_ = Clamp(outerAngle, 0.0f, DEFAULT_ANGLE);
}

void SoundSource3D::SetFarDistance(float distance)
{
    farDistance_ = Max(distance, 0.0f);
}

void SoundSource3D::SetNearDistance(float distance)
{
    nearDistance_ = Max(distance, 0.0f);
}

void SoundSource3D::SetInnerAngle(float angle)
{
    innerAngle_ = Clamp(angle, 0.0f, DEFAULT_ANGLE);
}

void SoundSource3D::SetOuterAngle(float angle)
{
    outerAngle_ = Clamp(angle, 0.0f, DEFAULT_ANGLE);
}

void SoundSource3D::SetRolloffFactor(float factor)
{
    rolloffFactor_ = Max(factor, MIN_ROLLOFF);
}

SoundListener* SoundSource3D::FindListener(const Vector3& position) const
{
    // Listener must either be sceneless or in the same scene, else attenuate sound to silence
    SoundListener* listener = audio_->GetNearestListener(position, GetScene());
    return listener && listener->IsEnabledEffective() && (!listener->GetScene() || listener->GetScene() == GetScene()) ? listener : nullptr;
}

float SoundSource3D::GetGainAt(const Vector3& position) const
{
    const float gain = DistanceGain((position - node_->GetWorldPosition()).Length(), nearDistance_, farDistance_, rolloffFactor_);
    if (innerAngle_ >= DEFAULT_ANGLE || outerAngle_ <= 0.0f)
        return gain;

    // Angle attenuation
    const Vector3 relativePos = node_->GetWorldRotation().Inverse() * (position - node_->GetWorldPosition());
    const float angle = acosf(Vector3::FORWARD.DotProduct(relativePos.Normalized())) * M_RADTODEG * 2.0f;
    const float angleInterval = Max(outerAngle_ - innerAngle_, 0.0f);
    if (angle <= innerAngle_)
        return gain;
    return angleInterval > 0.0f
        ? gain * powf(1.0f - Clamp(angle - innerAngle_, 0.0f, angleInterval) / angleInterval, rolloffFactor_)
        : 0.0f;
}

void SoundSource3D::CalculateAttenuation()
{
    if (!audio_)
        return;

    dopplerListener_ = nullptr;
    listenerIndex_ = -1;
    directShare_ = 1.0f;
    attenuation_ = 0.0f;
    if (!node_)
        return;

    if (SoundListener* listener = FindListener(node_->GetWorldPosition()))
    {
        Node* listenerNode = listener->GetNode();
        const Vector3 relativePos
            = listenerNode->GetWorldRotation().Inverse() * (node_->GetWorldPosition() - listenerNode->GetWorldPosition());
        dopplerListener_ = listener;
        listenerIndex_ = audio_->GetListenerIndex(listener);
        listenerDistance_ = relativePos.Length();
        attenuation_ = GetGainAt(listenerNode->GetWorldPosition());

        const Vector3 direction = relativePos.Normalized();
        panning_ = direction.x_;
        reach_ = direction.z_;
    }
    AddRelays();
}

void SoundSource3D::AddRelays()
{
    // Mono on stereo: a side is gain * (1 +- panning), so all ways together are exactly one gain and one panning.
    // (Stereo sounds aren't panned; surround multiplies panning with reach, so there the sum is only near.)
    const float direct = attenuation_;
    float gain = direct;
    float panning = direct * panning_;
    float reach = direct * reach_;
    float loudest = direct;
    for (const SoundRelay* relay : audio_->GetSoundRelays())
    {
        if (relay->scene_ != GetScene() || (!relay->types_.empty() && !relay->types_.contains(soundTypeHash_)))
            continue;
        const float distance = (relay->microphone_ - node_->GetWorldPosition()).Length();
        if (distance >= relay->range_)
            continue;
        const float fade = Min((relay->range_ - distance) / (0.2f * relay->range_), 1.0f);
        const float taken = GetGainAt(relay->microphone_) * fade * relay->gain_;
        SoundListener* listener = taken > 0.0f ? FindListener(relay->speaker_) : nullptr;
        if (!listener)
            continue;
        Node* listenerNode = listener->GetNode();
        const Vector3 relativePos
            = listenerNode->GetWorldRotation().Inverse() * (relay->speaker_ - listenerNode->GetWorldPosition());
        const float heard = taken * DistanceGain(relativePos.Length(), relay->nearDistance_, relay->farDistance_, DEFAULT_ROLLOFF);
        const Vector3 direction = relativePos.Normalized();
        gain += heard;
        if (heard > loudest)  // one voice, so one listener's surroundings
        {
            loudest = heard;
            listenerIndex_ = audio_->GetListenerIndex(listener);
        }
        panning += heard * direction.x_;
        reach += heard * direction.z_;
    }
    if (gain <= direct)
        return;
    attenuation_ = Min(gain, 1.0f);
    panning_ = panning / gain;
    reach_ = reach / gain;
    directShare_ = direct / gain;
}

}
