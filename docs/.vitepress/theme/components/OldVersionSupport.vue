<script>
// Shared by every page view, so the data is only loaded once per full page load.
let loading;
</script>

<script setup>
/**
 * Keeps pages in old versions of the docs useful. Does nothing in main.
 *
 * - Links to (or redirects to) the same page in main, for pages that set
 *   "latestVersion" to "banner" or "redirect" in frontmatter.
 * - Shows a banner on pages for things that have since been discontinued.
 * - Repairs external links that have since been fixed in main.
 *
 * The last two use old_versions.json. Copies of this component in release
 * branches read the file from main, so changes to its format must be backward
 * compatible. See docs/en/contribute/docs.md.
 */
import { computed, onMounted, shallowRef, watch } from "vue";
import { onContentUpdated, useData } from "vitepress";

const MAIN_URL = "https://docs.px4.io/main/";
const CACHE_KEY = "px4-old-versions";

const { site, page, frontmatter, theme } = useData();
const data = shallowRef({ pages: {}, links: new Map() });

const isOldVersion = computed(() => site.value.title !== "PX4 Guide (main)");

// Splits "en/contribute/docs.md" into "en" and "contribute/docs"
const location = computed(() => {
  const [, locale, path] = page.value.relativePath.match(
    /^(?:([^/]+)\/)?(.*)\.md$/
  ) ?? [null, "en", ""];
  return { locale: locale ?? "en", path };
});

const mainUrl = (path) =>
  `${MAIN_URL}${location.value.locale}/${path.replace(/(^|\/)index$/, "$1")}`;

const latestUrl = computed(() =>
  isOldVersion.value && frontmatter.value.latestVersion
    ? mainUrl(location.value.path)
    : null
);

// Pages with "discontinued" in frontmatter already say so in their own text
const discontinued = computed(() => {
  if (!isOldVersion.value || frontmatter.value.discontinued) return null;
  const entry = data.value.pages[location.value.path];
  return entry?.status === "discontinued" ? entry : null;
});

// Links in the page and in the table can be encoded differently
function normalizeUrl(url) {
  try {
    const { protocol, href } = new URL(url);
    return protocol === "https:" || protocol === "http:" ? href : null;
  } catch {
    return null;
  }
}

function setData(json) {
  const links = new Map();
  for (const [from, to] of Object.entries(json?.links ?? {})) {
    const target = normalizeUrl(to);
    if (target) links.set(normalizeUrl(from), target);
  }
  data.value = { pages: json?.pages ?? {}, links };
  repairLinks();
}

function repairLinks() {
  if (!isOldVersion.value) return;
  for (const a of document.querySelectorAll('.vp-doc a[href^="http"]')) {
    // Always look up the link as written, even if older data changed it
    const original = a.dataset.originalHref ?? a.getAttribute("href");
    const target = data.value.links.get(normalizeUrl(original));
    if (target) {
      a.dataset.originalHref = original;
      a.href = target;
    } else if (a.dataset.originalHref) {
      a.href = original;
      delete a.dataset.originalHref;
    }
  }
}

// Each source replaces the one before: the copy in this build, the last copy
// fetched by this browser, then the current file in main.
async function loadData(apply) {
  let latest;
  const use = (json) => {
    latest = json;
    apply(json);
  };

  const fetched = fetch(theme.value.oldVersionsUrl).then((res) => {
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.json();
  });
  fetched.catch(() => {}); // Handled below

  try {
    const cached = JSON.parse(localStorage.getItem(CACHE_KEY));
    use(cached ?? (await import("../../old_versions.json")).default);
  } catch {}

  try {
    use(await fetched);
    localStorage.setItem(CACHE_KEY, JSON.stringify(latest));
  } catch {}

  return latest;
}

onContentUpdated(repairLinks);

onMounted(() => {
  if (!isOldVersion.value) return;

  if (loading) loading.then(setData);
  else loading = loadData(setData);

  watch(
    latestUrl,
    (url) => {
      if (url && frontmatter.value.latestVersion === "redirect") {
        window.location.replace(url);
      }
    },
    { immediate: true }
  );
});
</script>

<template>
  <!-- target="_self" stops the router resolving links to main in this version -->
  <div v-if="latestUrl" class="custom-block danger">
    <p class="custom-block-title">
      This page may be out of date.
      <a :href="latestUrl" target="_self">See the latest version</a>.
    </p>
  </div>
  <div v-if="discontinued" class="custom-block danger">
    <p class="custom-block-title">
      This product has been discontinued.
      <a v-if="discontinued.link" :href="mainUrl(discontinued.link)" target="_self">See the latest information</a>.
    </p>
  </div>
</template>

<style scoped>
.custom-block {
  margin-bottom: 24px;
}
</style>
