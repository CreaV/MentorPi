/**
 * Dark high-contrast FPV tactical HUD theme tokens.
 */
export const THEME = {
  bg: '#090D12',
  bgElevated: '#111822',
  bgPanel: 'rgba(13, 19, 28, 0.84)',
  bgGlass: 'rgba(13, 19, 28, 0.68)',
  bgDrawer: 'rgba(11, 16, 24, 0.96)',
  border: 'rgba(148, 163, 184, 0.22)',
  borderStrong: 'rgba(148, 163, 184, 0.42)',

  text: '#F1F5F9',
  textSecondary: '#94A3B8',
  textMuted: '#64748B',

  accent: '#38BDF8',      // Sky cyan — primary interactive
  accentDim: 'rgba(56, 189, 248, 0.2)',
  gimbal: '#A78BFA',      // Violet — gimbal mode indicator
  gimbalDim: 'rgba(167, 139, 250, 0.22)',

  ok: '#22C55E',          // Emerald — healthy / connected
  okDim: 'rgba(34, 197, 94, 0.2)',
  warn: '#F59E0B',        // Amber — caution / slow zone / low bat
  warnDim: 'rgba(245, 158, 11, 0.22)',
  danger: '#EF4444',      // Red — E-Stop / blocked / critical
  dangerDim: 'rgba(239, 68, 68, 0.26)',

  radiusSm: 8,
  radiusMd: 12,
  radiusLg: 16,
  radiusPill: 999,
} as const;
