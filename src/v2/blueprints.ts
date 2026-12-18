import type { BrickRole, BrickSlot } from './types.ts';

/**
 * Compiles the 64-brick Self-Supporting Corbelled Lunar Regolith Vault (Monographs 03 & 11).
 *
 * Geometry is engineered with real dry-stacked static equilibrium under Rapier3D gravity:
 *   - 4 longitudinal bays along Z (z = -0.99, -0.33, +0.33, +0.99 m) -> open drive-through shelter tunnel!
 *   - Course 0 (y = 0.12 m): 16 FOUNDATION footings (inner x = ±0.88, outer x = ±1.34)
 *   - Course 1 (y = 0.36 m): 8 inner CORBEL_1 (x = ±0.76, width 0.56 m) + 8 outer BUTTRESS_1 (x = ±1.28)
 *   - Course 2 (y = 0.60 m): 8 outer BUTTRESS_2 counterweights (x = ±0.96, 24 kg) + 8 inner CORBEL_2 (x = ±0.50)
 *       * Counterweight Invariant: Placing CORBEL_2 BEFORE BUTTRESS_2 shifts the combined (CORBEL_1 + CORBEL_2)
 *         center of mass inside the FOUNDATION pivot edge (0.66 m), causing a REAL gravity collapse in Rapier3D!
 *       * Placing BUTTRESS_2 FIRST pins CORBEL_1's outer tail with +3.2 N·m/g stabilizing margin -> 0° tilt!
 *   - Course 3 (y = 0.84 m): 8 outer BUTTRESS_3 counterweights (x = ±0.72, 26 kg) + 4 central KEYSTONE slabs (x = 0)
 *   - Course 4 (y = 1.08 m): 4 ridge CROWN_CAP keystones (x = 0)
 *
 * Total: 16 + 16 + 16 + 12 + 4 = 64 permanent interlocking bricks, zero temporary ramps required.
 */

export const VAULT_BAYS = [-0.99, -0.33, 0.33, 0.99] as const;
export const BRICK_HEIGHT = 0.24;
export const BRICK_BAY_LEN = 0.62;

export function compileCorbelledVaultBlueprint(): BrickSlot[] {
  const slots: BrickSlot[] = [];
  let idx = 0;

  const pushSlot = (
    id: string,
    tier: number,
    bay: number,
    side: -1 | 0 | 1,
    role: BrickRole,
    x: number,
    z: number,
    sx: number,
    sz: number,
    massKg: number,
    safePrereqs: string[],
    naivePrereqs: string[],
    safeOrder: number,
    naiveOrder: number,
  ) => {
    slots.push({
      id,
      index: idx++,
      tier,
      bay,
      side,
      role,
      pos: { x, y: BRICK_HEIGHT * 0.5 + tier * BRICK_HEIGHT, z },
      size: { x: sx, y: BRICK_HEIGHT, z: sz },
      massKg,
      safePrereqs,
      naivePrereqs,
      safeOrder,
      naiveOrder,
    });
  };

  const sTag = (s: -1 | 1) => (s < 0 ? 'L' : 'R');

  // Tier 0: Foundations (16 bricks)
  for (let b = 0; b < VAULT_BAYS.length; b++) {
    const z = VAULT_BAYS[b];
    for (const side of [-1, 1] as const) {
      const st = sTag(side);
      // Inner foundation covers [0.66, 1.10]
      pushSlot(
        `T0_FIN_${st}${b}`,
        0,
        b,
        side,
        'FOUNDATION',
        side * 0.88,
        z,
        0.44,
        BRICK_BAY_LEN,
        22.0,
        [],
        [],
        b * 2 + (side < 0 ? 0 : 1),
        b * 2 + (side < 0 ? 0 : 1),
      );
      // Outer foundation covers [1.12, 1.56]
      pushSlot(
        `T0_FOUT_${st}${b}`,
        0,
        b,
        side,
        'FOUNDATION',
        side * 1.34,
        z,
        0.44,
        BRICK_BAY_LEN,
        22.0,
        [],
        [],
        10 + b * 2 + (side < 0 ? 0 : 1),
        40 + b * 2 + (side < 0 ? 0 : 1), // Naive skips outer footings while greedily rushing the arch!
      );
    }
  }

  // Tier 1: Corbel 1 + Buttress 1 (16 bricks)
  for (let b = 0; b < VAULT_BAYS.length; b++) {
    const z = VAULT_BAYS[b];
    for (const side of [-1, 1] as const) {
      const st = sTag(side);
      // Corbel 1 covers [0.48, 1.04] (0.56 m wide; CoM at 0.76 is +0.10 m inside pivot 0.66)
      pushSlot(
        `T1_COR1_${st}${b}`,
        1,
        b,
        side,
        'CORBEL',
        side * 0.76,
        z,
        0.56,
        BRICK_BAY_LEN,
        22.5,
        [`T0_FIN_${st}${b}`],
        [`T0_FIN_${st}${b}`],
        20 + b * 2 + (side < 0 ? 0 : 1),
        10 + b * 2 + (side < 0 ? 0 : 1),
      );
      // Buttress 1 covers [1.06, 1.50] (0.44 m wide; sits on T0_FOUT and outer lip of T0_FIN)
      pushSlot(
        `T1_BUT1_${st}${b}`,
        1,
        b,
        side,
        'BUTTRESS',
        side * 1.28,
        z,
        0.44,
        BRICK_BAY_LEN,
        20.0,
        [`T0_FOUT_${st}${b}`, `T0_FIN_${st}${b}`],
        [`T0_FOUT_${st}${b}`],
        30 + b * 2 + (side < 0 ? 0 : 1),
        50 + b * 2 + (side < 0 ? 0 : 1), // Naive delays outer buttresses!
      );
    }
  }

  // Tier 2: Counterweight Buttress 2 (MUST go first in Safe!) + Corbel 2 (16 bricks)
  for (let b = 0; b < VAULT_BAYS.length; b++) {
    const z = VAULT_BAYS[b];
    for (const side of [-1, 1] as const) {
      const st = sTag(side);
      // Buttress 2 covers [0.74, 1.18] (0.44 m wide; overlaps C1 tail [0.74, 1.04] = 68% bearing!)
      pushSlot(
        `T2_BUT2_${st}${b}`,
        2,
        b,
        side,
        'BUTTRESS',
        side * 0.96,
        z,
        0.44,
        BRICK_BAY_LEN,
        28.0,
        [`T1_COR1_${st}${b}`, `T1_BUT1_${st}${b}`],
        [`T1_COR1_${st}${b}`, `T1_BUT1_${st}${b}`],
        40 + b * 2 + (side < 0 ? 0 : 1),
        60 + b * 2 + (side < 0 ? 0 : 1), // Naive places AFTER Corbel 2 -> collapse!
      );
      // Corbel 2 covers [0.28, 0.72] (0.44 m wide; 2 cm gap from B2).
      // Without B2 pinning C1's tail, C1+C2 combined CoM is 0.635 < 0.66 -> TIPS INWARD!
      pushSlot(
        `T2_COR2_${st}${b}`,
        2,
        b,
        side,
        'CORBEL',
        side * 0.50,
        z,
        0.44,
        BRICK_BAY_LEN,
        19.5,
        [`T1_COR1_${st}${b}`, `T2_BUT2_${st}${b}`], // Safe enforces counterweight invariant!
        [`T1_COR1_${st}${b}`],                     // Naive ignores counterweight!
        50 + b * 2 + (side < 0 ? 0 : 1),
        20 + b * 2 + (side < 0 ? 0 : 1),           // Naive greedily builds inner arch first -> instant tipping!
      );
    }
  }

  // Tier 3: Counterweight Buttress 3 + Central Keystone Bridge (12 bricks)
  for (let b = 0; b < VAULT_BAYS.length; b++) {
    const z = VAULT_BAYS[b];
    for (const side of [-1, 1] as const) {
      const st = sTag(side);
      // Buttress 3 covers [0.50, 0.94] (pins C2 outer tail [0.50, 0.72] & rests on B2 [0.74, 0.94])
      pushSlot(
        `T3_BUT3_${st}${b}`,
        3,
        b,
        side,
        'BUTTRESS',
        side * 0.72,
        z,
        0.44,
        BRICK_BAY_LEN,
        26.0,
        [`T2_COR2_${st}${b}`, `T2_BUT2_${st}${b}`],
        [`T2_COR2_${st}${b}`, `T2_BUT2_${st}${b}`],
        60 + b * 2 + (side < 0 ? 0 : 1),
        75 + b * 2 + (side < 0 ? 0 : 1),
      );
    }
    // Central Keystone spans [-0.46, +0.46] (0.92 m span resting 0.18 m on each C2 nose!)
    pushSlot(
      `T3_KEY_C${b}`,
      3,
      b,
      0,
      'KEYSTONE',
      0.0,
      z,
      0.92,
      BRICK_BAY_LEN,
      24.0,
      [`T2_COR2_L${b}`, `T2_COR2_R${b}`, `T3_BUT3_L${b}`, `T3_BUT3_R${b}`],
      [`T2_COR2_L${b}`, `T2_COR2_R${b}`],
      70 + b,
      52 + b,
    );
  }

  // Tier 4: Crown Cap Ridge (4 bricks)
  for (let b = 0; b < VAULT_BAYS.length; b++) {
    const z = VAULT_BAYS[b];
    pushSlot(
      `T4_CAP_C${b}`,
      4,
      b,
      0,
      'KEYSTONE',
      0.0,
      z,
      0.72,
      BRICK_BAY_LEN,
      18.0,
      [`T3_KEY_C${b}`, `T3_BUT3_L${b}`, `T3_BUT3_R${b}`],
      [`T3_KEY_C${b}`],
      80 + b,
      85 + b,
    );
  }

  return slots;
}
