import { shallowRef } from "vue";

const MAIN_URL = "https://docs.px4.io/main/";

// Contents of the files. Null in main, and until they are loaded.
export const discontinuedProducts = shallowRef(null);
export const externalRedirects = shallowRef(null);

// Each source replaces the one before: the copy in this build or the last copy
// fetched by this browser, then the current file in main.
async function loadFile(target, url, cacheKey, importBundled) {
  const fetched = fetch(url).then((res) => {
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.json();
  });
  fetched.catch(() => {}); // Handled below

  try {
    const cached = JSON.parse(localStorage.getItem(cacheKey));
    target.value = cached ?? (await importBundled()).default;
  } catch {}

  try {
    target.value = (await fetched) ?? {};
    localStorage.setItem(cacheKey, JSON.stringify(target.value));
  } catch {}
}

// Only loads the files once per full page load
let loading = false;
export function loadFiles(theme) {
  if (loading) return;
  loading = true;
  loadFile(discontinuedProducts, theme.discontinuedProductsUrl, "px4-discontinued-products", () => import("../discontinued_products.json"));
  loadFile(externalRedirects, theme.externalRedirectsUrl, "px4-external-redirects", () => import("../external_redirects.json"));
}

export const isMain = (site) => site.title === "PX4 Guide (main)";

// Splits "en/contribute/docs.md" into "en" and "contribute/docs"
export function splitPath(relativePath) {
  const [, locale, path] = relativePath.match(/^(?:([^/]+)\/)?(.*)\.md$/) ?? [null, "en", ""];
  return { locale: locale ?? "en", path };
}

export const mainUrl = (locale, path) => `${MAIN_URL}${locale}/${path.replace(/(^|\/)index$/, "$1")}`;
