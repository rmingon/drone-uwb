export default {
  content: [
    "./index.html",
    "./src/**/*.{vue,js,ts,jsx,tsx}",
  ],
  theme: {
    extend: {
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
