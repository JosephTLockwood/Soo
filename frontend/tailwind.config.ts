import type { Config } from "tailwindcss";

// All values come from the theme tokens in src/index.css.
const token = (name: string) => `rgb(var(--${name}) / <alpha-value>)`;
const names = [
  "bg", "panel", "raised", "sunken", "hover", "line", "line-strong", "rule", "fg", "muted", "faint", "heading",
  "accent", "accent-fg", "focus", "weld", "travel", "rapid", "on", "off", "bad", "warn", "good", "info", "select",
  "syn-kw", "syn-m", "syn-f", "syn-num", "syn-sys",
];

export default {
  content: ["./index.html", "./src/**/*.{ts,tsx}"],
  theme: {
    extend: {
      fontFamily: {
        sans: ["var(--font-sans)"],
        mono: ["var(--font-mono)"],
        display: ["var(--font-display)"],
      },
      fontSize: {
        "2xs": ["var(--fs-2xs)", { lineHeight: "1.35" }],
        xs: ["var(--fs-xs)", { lineHeight: "1.4" }],
        sm: ["var(--fs-sm)", { lineHeight: "1.45" }],
        base: ["var(--fs-base)", { lineHeight: "1.45" }],
        lg: ["var(--fs-lg)", { lineHeight: "1.35" }],
      },
      colors: Object.fromEntries(names.map((n) => [n, token(n)])),
      borderRadius: { DEFAULT: "var(--radius)", md: "var(--radius)", lg: "var(--radius-lg)", xl: "var(--radius-lg)" },
      boxShadow: {
        pop: "var(--shadow-pop)",
        float: "var(--shadow-overlay)",
      },
      keyframes: {
        "fade-in": { from: { opacity: "0" }, to: { opacity: "1" } },
        "zoom-in": {
          from: { opacity: "0", transform: "translate(-50%, -48%) scale(0.98)" },
          to: { opacity: "1", transform: "translate(-50%, -50%) scale(1)" },
        },
        "slide-up": { from: { opacity: "0", transform: "translateY(6px)" }, to: { opacity: "1", transform: "none" } },
        pulse2: { "0%,100%": { opacity: "1" }, "50%": { opacity: "0.45" } },
      },
      animation: {
        "fade-in": "fade-in 120ms ease-out",
        "zoom-in": "zoom-in 140ms ease-out",
        "slide-up": "slide-up 160ms ease-out",
        pulse2: "pulse2 1.6s ease-in-out infinite",
      },
    },
  },
  plugins: [],
} satisfies Config;
