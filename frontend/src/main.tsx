// One type family for both looks (layout must not shift when the theme changes).
import "@fontsource/ibm-plex-sans/400.css";
import "@fontsource/ibm-plex-sans/500.css";
import "@fontsource/ibm-plex-sans/600.css";
import "@fontsource/ibm-plex-mono/400.css";
import "@fontsource/ibm-plex-mono/500.css";
import "@fontsource/ibm-plex-mono/600.css";
import "./index.css";

import { StrictMode } from "react";
import { createRoot } from "react-dom/client";
import { createApi, createHttpTransport, readToken } from "@/api/client";
import { App } from "./App";
import { boot, useApp, watchSystemTheme } from "./store/app";
import { applyTheme } from "./theme";
import { APP_NAME } from "./brand";

async function start() {
  const search = window.location.search;
  applyTheme(useApp.getState().theme);
  watchSystemTheme();
  document.title = APP_NAME;

  createRoot(document.getElementById("root")!).render(
    <StrictMode>
      <App />
    </StrictMode>,
  );

  await boot(createApi(createHttpTransport(readToken(search))));
}

void start();
