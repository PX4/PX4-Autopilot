// https://vitepress.dev/guide/custom-theme
import { h } from "vue";

import DefaultTheme from "vitepress/theme";
import "./style.css";

// To support medium-zoom - like setup()
import { onMounted, watch, nextTick } from "vue";
import { useRoute } from "vitepress";
import mediumZoom from "medium-zoom";

// For https://www.npmjs.com/package/lite-youtube-embed
import { inBrowser } from "vitepress";
import "lite-youtube-embed/src/lite-yt-embed.css";
if (inBrowser) {
  // @ts-ignore
  import("lite-youtube-embed");
}

// Support redirect plugin
import Redirect from "./components/Redirect.vue";

// Toast shown once per page load, announcing the current docs version
import VersionToast from "./components/VersionToast.vue";

// Banners and link repair for old versions of the docs
import OldVersionSupport from "./components/OldVersionSupport.vue";

// Badge and warning added to pages by discontinued_plugin.mjs
import Discontinued from "./components/Discontinued.vue";
import { discontinuedProducts } from "./old_versions.js";
import { markSiteSidebars } from "../mark_sidebar.mjs";

import { createDynamicNav, DynamicNav } from "vp-dynamic-nav";

// Tabs: https://github.com/Red-Asuka/vitepress-plugin-tabs
import { Tab, Tabs } from "vue3-tabs-component";
import "@red-asuka/vitepress-plugin-tabs/dist/style.css";

/** @type {import('vitepress').Theme} */
export default {
  // createDynamicNav(DefaultTheme).Layout is a parameterless function that
  // doesn't forward slots passed to it, so its nav-bar slots are reproduced
  // here directly against DefaultTheme.Layout instead of nesting through it
  // (nesting silently drops any slot we'd add, e.g. layout-top for the toast).
  extends: createDynamicNav(DefaultTheme),
  Layout: () =>
    h(DefaultTheme.Layout, null, {
      "nav-bar-content-before": () => h(DynamicNav),
      "nav-screen-content-after": () => h(DynamicNav, { screen: true }),
      "layout-top": () => h(VersionToast),
      "doc-before": () => h(OldVersionSupport),
    }),
  enhanceApp({ app, router, siteData }) {
    app.component("Redirect", Redirect); //Redirect plugin
    app.component("Discontinued", Discontinued);
    // Only loaded in the browser, by old versions
    watch(discontinuedProducts, (products) => {
      siteData.value = markSiteSidebars(siteData.value, products);
    });
    //Tabs: https://github.com/Red-Asuka/vitepress-plugin-tabs
    app.component("Tab", Tab);
    app.component("Tabs", Tabs);
    // Global build time variable
    app.config.globalProperties.$buildTime = JSON.stringify(
      new Date().toISOString()
    );
  },

  // to support medium zoom: https://github.com/vuejs/vitepress/issues/854
  setup() {
    const route = useRoute();
    const initZoom = () => {
      //mediumZoom("[data-zoomable]", { background: "var(--vp-c-bg)" });
      mediumZoom(".main img", { background: "var(--vp-c-bg)" });
    };
    onMounted(() => {
      initZoom();
      // Re-scroll to hash after fonts/layout settle. Firefox does not re-scroll
      // after late layout shifts on huge pages (e.g. parameter_reference), so
      // the initial anchor jump lands far off. Run only on initial load.
      if (inBrowser && location.hash) {
        const id = decodeURIComponent(location.hash.slice(1));
        const fontsReady = document.fonts?.ready ?? Promise.resolve();
        const loadReady =
          document.readyState === "complete"
            ? Promise.resolve()
            : new Promise((r) =>
                window.addEventListener("load", r, { once: true })
              );
        Promise.all([fontsReady, loadReady]).then(() => {
          requestAnimationFrame(() =>
            requestAnimationFrame(() => {
              const el = document.getElementById(id);
              if (el) el.scrollIntoView();
            })
          );
        });
      }
    });
    watch(
      () => route.path,
      () => nextTick(() => initZoom())
    );
  },
  //end to support medium zoom
};
