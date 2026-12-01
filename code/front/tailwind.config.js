/** @type {import('tailwindcss').Config} */
export default {
  content: [
    "./index.html",
    "./src/**/*.{vue,js,ts,jsx,tsx}",
  ],
  theme: {
    extend: {
      /* A drawing on graph paper: black ink for what is fixed, a blue pen for
         what moves, red kept for what is wrong. src/three/plan.ts repeats the
         paper, ink and pen values for the canvas. */
      colors: {
        paper: '#fdfcf9',
        ink: '#17181a',
        graphite: '#6d6c67',
        hair: '#dedad1',
        bistre: '#a36c3d',
        pen: '#1b3fb5',
        fault: '#bd2a1b',
      },
      fontFamily: {
        sans: ['"IBM Plex Sans"', 'system-ui', 'sans-serif'],
        mono: ['"IBM Plex Mono"', 'ui-monospace', 'Menlo', 'monospace'],
      },
    },
  },
  plugins: [],
}
