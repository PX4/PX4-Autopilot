<script setup>
/**
 * Badge or notice for a discontinued or superseded product. Added to every page by
 * discontinued_plugin.mjs, and only shown if discontinued_products.json lists the page.
 */
import { computed } from "vue";
import { useData, withBase } from "vitepress";
import { VPBadge } from "vitepress/theme";
import {
  discontinuedProducts,
  isMain,
  mainUrl,
  splitPath,
} from "../old_versions.js";

const props = defineProps({
  badge: Boolean, // Show the badge instead of the notice
  entry: String, // JSON from the file when the docs were built, if listed then
});

const { site, page } = useData();
const location = computed(() => splitPath(page.value.relativePath));

const product = computed(() => {
  if (discontinuedProducts.value) {
    return discontinuedProducts.value[location.value.path] ?? {};
  }
  return props.entry ? JSON.parse(props.entry) : {};
});
const isDiscontinued = computed(() => product.value.status === "discontinued");
const isSuperseded = computed(() => product.value.status === "superseded");

// Old versions link to pages in main. target="_self" stops the router resolving
// those links in this version.
function pageLink(path) {
  const { locale } = location.value;
  return isMain(site.value)
    ? { href: withBase(`/${locale}/${path}`) }
    : { href: mainUrl(locale, path), target: "_self" };
}

// Such as "discontinued (2026-08/main)". "main" shows which version the link opens.
const text = computed(() => {
  const details = [
    product.value.discontinuedDate,
    !isMain(site.value) && "main",
  ];
  const shown = details.filter(Boolean).join("/");
  return shown ? `discontinued (${shown})` : "discontinued";
});

const link = computed(() => {
  // Pages in main do not link to themselves
  if (!isMain(site.value) || product.value.link !== location.value.path) {
    return pageLink(product.value.link);
  }
  return location.value.path.startsWith("flight_controller/")
    ? pageLink("flight_controller/autopilot_discontinued")
    : null;
});

const replacement = computed(() => {
  const { name, link } = product.value.supersededBy ?? {};
  if (!name) return null;
  if (!link) return { name };
  return /^https?:/.test(link)
    ? { name, link: { href: link, target: "_blank", rel: "noreferrer" } }
    : { name, link: pageLink(link) };
});
</script>

<template>
  <VPBadge v-if="badge && isDiscontinued" type="info" text="Discontinued" />
  <div v-else-if="!badge && isDiscontinued" class="warning custom-block">
    <p class="custom-block-title">WARNING</p>
    <p>
      This product has been
      <a v-if="link" v-bind="link">{{ text }}</a>
      <template v-else>{{ text }}</template
      >.
      <template v-if="replacement">
        It has been superseded by
        <a v-if="replacement.link" v-bind="replacement.link">{{ replacement.name }}</a>
        <template v-else>{{ replacement.name }}</template
        >.
      </template>
      <template v-if="product.supported === true">It may still be supported by PX4.</template>
    </p>
  </div>
  <div v-else-if="!badge && isSuperseded && replacement" class="info custom-block">
    <p class="custom-block-title">INFO</p>
    <p>
      This product has been superseded by
      <a v-if="replacement.link" v-bind="replacement.link">{{ replacement.name }}</a>
      <template v-else>{{ replacement.name }}</template
      >.
    </p>
  </div>
</template>
