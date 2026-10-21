import { afterEach, describe, expect, it, vi } from "vitest";
import { isThemeMode, resolveTheme } from "./theme";

function stubOs(dark: boolean) {
  vi.stubGlobal("window", { matchMedia: () => ({ matches: dark, addEventListener() {}, removeEventListener() {} }) });
}

describe("theme mode", () => {
  afterEach(() => vi.unstubAllGlobals());

  it("maps light to Blueprint and dark to Graphite", () => {
    expect(resolveTheme("light")).toBe("blueprint");
    expect(resolveTheme("dark")).toBe("graphite");
  });

  it("system follows the OS preference", () => {
    stubOs(false);
    expect(resolveTheme("system")).toBe("blueprint");
    stubOs(true);
    expect(resolveTheme("system")).toBe("graphite");
  });

  it("validates stored values", () => {
    expect(isThemeMode("system")).toBe(true);
    expect(isThemeMode("control")).toBe(false);
    expect(isThemeMode(null)).toBe(false);
  });
});
