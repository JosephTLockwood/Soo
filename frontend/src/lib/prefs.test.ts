// @vitest-environment jsdom
import { beforeEach, describe, expect, it, vi } from "vitest";
import { getPref, loadPrefs, resetPrefs, setPref } from "./prefs";

describe("prefs", () => {
  beforeEach(() => {
    resetPrefs();
    localStorage.clear();
  });

  it("reads what the back end kept, over an empty localStorage (a new origin each launch)", async () => {
    expect(getPref("arc3d.themeMode")).toBeNull();
    const savePrefs = vi.fn(async () => ({}));
    await loadPrefs({ prefs: async () => ({ prefs: { "arc3d.themeMode": "dark", "arc3d.panelHeight": "420" } }), savePrefs });
    expect(getPref("arc3d.themeMode")).toBe("dark");
    expect(getPref("arc3d.panelHeight")).toBe("420");
    expect(savePrefs).not.toHaveBeenCalled();
  });

  it("writes a change to the back end and to localStorage", async () => {
    const savePrefs = vi.fn(async () => ({}));
    await loadPrefs({ prefs: async () => ({ prefs: {} }), savePrefs });
    setPref("arc3d.outDir", "C:\\out");
    expect(savePrefs).toHaveBeenCalledWith({ "arc3d.outDir": "C:\\out" });
    expect(getPref("arc3d.outDir")).toBe("C:\\out");
    expect(localStorage.getItem("arc3d.outDir")).toBe("C:\\out");
  });

  it("works without a back end that knows preferences", async () => {
    localStorage.setItem("arc3d.themeMode", "light");
    await loadPrefs({
      prefs: async () => {
        throw new Error("404");
      },
      savePrefs: async () => {
        throw new Error("404");
      },
    });
    expect(getPref("arc3d.themeMode")).toBe("light");
    expect(() => setPref("arc3d.themeMode", "dark")).not.toThrow();
    expect(getPref("arc3d.themeMode")).toBe("dark");
  });
});
