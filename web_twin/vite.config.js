import { defineConfig } from 'vite';

export default defineConfig({
  server: {
    host: '0.0.0.0',
    port: 5173,
    proxy: {
      '/api': {
        target: 'http://192.168.4.1',
        changeOrigin: true,
        timeout: 1500,
      },
    },
  },
});
