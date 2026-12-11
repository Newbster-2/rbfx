// Copyright (c) 2026 the rbfx project.
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT> or the accompanying LICENSE file.

#pragma once

#include <Urho3D/Container/Ptr.h>
#include <Urho3D/Container/RefCounted.h>
#include <Urho3D/Core/Assert.h>
#include <Urho3D/Core/Thread.h>

#include <EASTL/functional.h>
#include <EASTL/vector.h>

#include <type_traits>

namespace Urho3D
{

/// Signal that Jolt job threads can invoke concurrently. Use it as Signal<>.
/// Urho3D Signal<> cannot do this: it changes its list during the invocation and does not allow re-entry.
/// Handlers run on job threads and must be thread-safe.
/// Call Subscribe and Unsubscribe only on the main thread and outside of the Jolt update.
template <class Signature> class ContactSignal;

template <class... Args> class ContactSignal<void(Args...)>
{
public:
    /// Construct. The flag is true while invocations are possible.
    explicit ContactSignal(const bool& locked) : locked_(locked) {}

    /// Subscribe a handler of (Args...) or (Receiver*, Args...). An expired receiver is not invoked.
    template <class Receiver, class Callback> void Subscribe(Receiver* receiver, Callback handler)
    {
        RemoveElements(nullptr);
        subscriptions_.push_back({WeakPtr<RefCounted>(static_cast<RefCounted*>(receiver)),
            [handler](RefCounted* receiverPtr, Args... args)
            {
                if constexpr (std::is_member_function_pointer_v<Callback>)
                    (static_cast<Receiver*>(receiverPtr)->*handler)(args...);
                else if constexpr (std::is_invocable_v<const Callback&, Receiver*, Args...>)
                    handler(static_cast<Receiver*>(receiverPtr), args...);
                else
                    handler(args...);
            }});
    }

    /// Remove all handlers of the receiver.
    void Unsubscribe(RefCounted* receiver) { RemoveElements(receiver); }

    /// Invoke the handlers in the order of subscription.
    void operator()(Args... args) const
    {
        for (const Subscription& subscription : subscriptions_)
        {
            if (RefCounted* receiver = subscription.receiver_.Get())
                subscription.handler_(receiver, args...);
        }
    }

private:
    struct Subscription
    {
        WeakPtr<RefCounted> receiver_;
        ea::function<void(RefCounted*, Args...)> handler_;
    };

    /// Remove the expired handlers and the handlers of the receiver.
    void RemoveElements(const RefCounted* receiver)
    {
        URHO3D_ASSERT(Thread::IsMainThread() && !locked_);
        ea::erase_if(subscriptions_, [receiver](const Subscription& subscription)
            { return !subscription.receiver_.Get() || subscription.receiver_.Get() == receiver; });
    }

    const bool& locked_;
    ea::vector<Subscription> subscriptions_;
};

}
