#pragma once
#include <cstdint>

namespace Miz0FFOffsets {
    // Static RVA relative to UnityFramework (or main executable if statically linked)
    constexpr uintptr_t MatchStaticPtr = 0x0; // Pointer chain to current Match instance
    constexpr uintptr_t LocalPlayer    = 0x0; // Match -> LocalPlayer*
    constexpr uintptr_t PlayerList     = 0x0; // Match -> List<Player*>
    constexpr uintptr_t ListItems      = 0x10; // Il2Cpp List items pointer
    constexpr uintptr_t ListCount      = 0x18; // Il2Cpp List count
    constexpr uintptr_t ArrayFirstElem = 0x20; // First element offset inside Il2CppArray

    // Camera & View-Projection Matrix (Unity Camera::m_WorldToClipMatrix)
    constexpr uintptr_t MainCamera     = 0x0; // LocalPlayer -> Camera*
    constexpr uintptr_t ViewMatrix     = 0x0; // 4x4 float matrix (64 bytes)
    constexpr uintptr_t CameraPos      = 0x0; // Vector3 camera world position

    // Player Fields (Unity Y-up coordinates)
    constexpr uintptr_t RootPos        = 0x0; // Vector3 feet / root position
    constexpr uintptr_t HeadPos        = 0x0; // Vector3 head bone position (0x0 = auto-calculated)
    constexpr uintptr_t TeamID         = 0x0; // int32
    constexpr uintptr_t CurHP          = 0x0; // int32 or float
    constexpr uintptr_t MaxHP          = 0x0; // int32 or float (200 in Free Fire)
    constexpr uintptr_t IsDead         = 0x0; // bool
    constexpr uintptr_t IsKnocked      = 0x0; // bool (downed state)
    constexpr uintptr_t IsBot          = 0x0; // Optional bool (0x0 = treat all as players)

    // Headshot Aimbot Fields (Writable Heap)
    constexpr uintptr_t AimRotation    = 0x0; // Quaternion (x, y, z, w) on LocalPlayer
    constexpr uintptr_t IsFiring       = 0x0; // bool on LocalPlayer
    constexpr uintptr_t IsSighting     = 0x0; // bool (ADS / scope) on LocalPlayer

    // Set true if CurHP/MaxHP are int32 (standard in Free Fire), false if float
    constexpr bool kHealthIsInt        = true;
}
