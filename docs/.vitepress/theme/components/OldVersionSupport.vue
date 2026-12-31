<script setup>
/**
 * Keeps pages in old versions of the docs useful. Does nothing in main.
 *
 * - Links to (or redirects to) the same page in main, for pages that set
 *   "latestVersion" to "banner" or "redirect" in frontmatter.
 * - Loads the list of discontinued products, which Discontinued.vue shows.
 * - Repairs external links that have since been fixed in main.
 *
 * The last two use discontinued_products.json and external_redirects.json. Release
 * branches read these files from main, so don't move them, and keep changes to
 * their format backward compatible. See docs/en/contribute/docs.md.
 */
import { computed, onMounted, watch } from "vue";
import { onContentUpdated, useData } from "vitepress";
import {
  externalRedirects,
  isMain,
  loadFiles,
  mainUrl,
  splitPath,
} from "../old_versions.js";

const { site, page, frontmatter, theme } = useData();

const isOldVersion = computed(() => !isMain(site.value));

const latestUrl = computed(() => {
  if (!isOldVersion.value || !frontmatter.value.latestVersion) return null;
  const { locale, path } = splitPath(page.value.relativePath);
  return mainUrl(locale, path);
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

const links = computed(() => {
  const map = new Map();
  for (const [from, to] of Object.entries(externalRedirects.value ?? {})) {
    const target = normalizeUrl(to);
    if (target) map.set(normalizeUrl(from), target);
  }
  return map;
});

function repairLinks() {
  if (!isOldVersion.value) return;
  for (const a of document.querySelectorAll('.vp-doc a[href^="http"]')) {
    // Always look up the link as written, even if older data changed it
    const original = a.dataset.originalHref ?? a.getAttribute("href");
    const target = links.value.get(normalizeUrl(original));
    if (target) {
      a.dataset.originalHref = original;
      a.href = target;
    } else if (a.dataset.originalHref) {
      a.href = original;
      delete a.dataset.originalHref;
    }
  }
}

onContentUpdated(repairLinks);

onMounted(() => {
  if (!isOldVersion.value) return;

  loadFiles(theme.value);
  watch(links, repairLinks, { immediate: true });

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
</template>

<style scoped>
.custom-block {
  margin-bottom: 24px;
}
</style>
