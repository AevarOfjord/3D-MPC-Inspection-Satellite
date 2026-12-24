// Colours from src/styles/tokens.css that also accept an opacity, such as
// `border-v4-border/80`. Tailwind drops the opacity form of
// `border-[color:var(--v4-border)]`, which leaves a white border.
const token = (name) =>
  `color-mix(in srgb, var(--v4-${name}) calc(<alpha-value> * 100%), transparent)`;

/** @type {import('tailwindcss').Config} */
export default {
  content: ["./index.html", "./src/**/*.{js,ts,jsx,tsx}"],
  theme: {
    extend: {
      fontFamily: {
        sans: ['Inter', 'sans-serif'],
      },
      colors: {
        slate: {
          950: '#0B0F19',
          900: '#111827',
          800: '#1F2937',
          700: '#374151',
          600: '#475569',
          500: '#64748B',
          400: '#94A3B8',
          300: '#CBD5E1',
          200: '#E2E8F0',
          100: '#F1F5F9',
          50:  '#F8FAFC',
        },
        v4: {
          border: token('border'),
          'surface-1': token('surface-1'),
          'surface-2': token('surface-2'),
        },
        accent: {
          cyan: '#06b6d4',
          fuchsia: '#d946ef',
          orange: '#f97316'
        }
      },
      backgroundImage: {
        'gradient-radial': 'radial-gradient(var(--tw-gradient-stops))',
        'glass-gradient': 'linear-gradient(135deg, rgba(255,255,255,0.05) 0%, rgba(255,255,255,0.01) 100%)'
      }
    },
  },
  plugins: [],
};
