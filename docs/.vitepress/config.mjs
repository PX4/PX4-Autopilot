import { defineConfig } from "vitepress";
import navbarData from "./navbar.json";
const getSidebar = require("./get_sidebar.js");

import openEditor from "open-editor"; // Open file locally via edit

// Tabs: https://github.com/Red-Asuka/vitepress-plugin-tabs
import tabsPlugin from "@red-asuka/vitepress-plugin-tabs";

// Badge, warning and sidebar mark for discontinued products
import discontinuedProducts from "./discontinued_products.json";
import discontinuedPlugin from "./discontinued_plugin.mjs";
import { markSidebar } from "./mark_sidebar.mjs";

const sidebar = (lang) =>
  markSidebar(getSidebar.sidebar(lang), discontinuedProducts);

// https://vitepress.dev/reference/site-config
export default defineConfig({
  title: "PX4 Guide (main)",
  description: "PX4 User and Developer Guide",
  base: process.env.BRANCH_NAME
    ? "/" + process.env.BRANCH_NAME + "/"
    : "/px4_user_guide/",
  srcExclude: [
    "de/**/*.md",
    "ja/**/*.md",
    "ru/**/*.md",
    "tr/**/*.md",
    //"ko/**/*.md",
    //"zh/**/*.md",
    //"uk/**/*.md",
    "**/_*.md", //Remove source docs that start with "_" (included/not rendered)
    // Translations are generated from en, so PR checks only need to build en
    ...(process.env.DOCS_EN_ONLY ? ["ko/**/*.md", "zh/**/*.md", "uk/**/*.md"] : []),
  ],
  ignoreDeadLinks: true,
  markdown: {
    math: true,
    config: (md) => {
      // use more markdown-it plugins!
      tabsPlugin(md); //https://github.com/Red-Asuka/vitepress-plugin-tabs
      discontinuedPlugin(md, discontinuedProducts);
    },
  },
  cleanUrls: true,

  vite: {
    ssr: {
      noExternal: ["vp-dynamic-nav"],
    },
    plugins: [
      {
        // Open file locally via edit
        name: "open-in-editor",
        configureServer(server) {
          server.middlewares.use("/__open-in-editor", (req, res, next) => {
            if (!req.url) return next();
            const q = new URL(req.url, "http://a.com").searchParams;
            const file = q.get("file");
            if (!file) return next();
            const line = Number.parseInt(q.get("line")) || 1;
            const column = Number.parseInt(q.get("column")) || 1;
            // Open editor if EDITOR environment variable is set
            if (typeof process.env.EDITOR !== "undefined") {
              openEditor([{ file, line, column }]);
            } else {
              console.warn(
                "EDITOR environment variable is not set. Skipping opening file."
              );
            }
            res.statusCode = 204;
            res.end();
          });
        },
      },
    ],
  },

  locales: {
    en: {
      label: "English",
      // other locale specific properties...
      themeConfig: {
        sidebar: sidebar("en"), // Generated sidebar from SUMMARY.md files
        editLink: {
          text:
            /* We get a github link if CI env is defined,
            or if it isn't defined and a local editor isn't defined) */
            typeof process.env.CI !== "undefined" ||
            typeof process.env.EDITOR === "undefined"
              ? "Edit on GitHub"
              : "Open in your editor",
          pattern:
            typeof process.env.CI !== "undefined" ||
            typeof process.env.EDITOR === "undefined"
              ? ({ filePath, frontmatter }) => {
                  if (frontmatter.newEditLink) {
                    //newEditLink defines a frontmatter key you can use to append a path to main
                    return `https://github.com/PX4/PX4-Autopilot/edit/main/docs/${frontmatter.newEditLink}`;
                  } else {
                    return `https://github.com/PX4/PX4-Autopilot/edit/main/docs/${filePath}`;
                  }
                }
              : (c) =>
                  `${
                    window.location.origin
                  }/__open-in-editor?file=${encodeURIComponent(
                    c.frontmatter.newEditLink
                      ? c.frontmatter.newEditLink
                      : c.filePath
                  )}`,
        },
      },
    },

    zh: {
      label: "中文 (Chinese)",
      lang: "zh-CN", // optional, will be added  as `lang` attribute on `html` tag
      themeConfig: {
        sidebar: sidebar("zh"),
      },
      // other locale specific properties...
    },
    ko: {
      label: "한국어 (Korean)",
      lang: "ko-KR", // optional, will be added  as `lang` attribute on `html` tag
      themeConfig: {
        sidebar: sidebar("ko"),
      },

      // other locale specific properties...
    },

    uk: {
      label: "Мови (Ukrainian)",
      lang: "uk-UA", // optional, will be added  as `lang` attribute on `html` tag
      themeConfig: {
        sidebar: sidebar("uk"),
      },

      // other locale specific properties...
    },
  },
  //Logs every page loaded on build. Good way to catch errors not caught by other things.
  async transformPageData(pageData, { siteConfig }) {
    console.log(pageData.filePath);
  },

  //

  themeConfig: {
    // https://vitepress.dev/reference/default-theme-config
    logo: "/px4-logo.svg",
    sidebar: sidebar("en"),

    editLink: {
      pattern: "https://crowdin.com/project/px4-user-guide",
      text: "Edit translation on Crowdin",
    },

    search: {
      provider: "local",
      /*
      provider: process.env.BRANCH_NAME ? "algolia" : "local",
      options: {
        appId: "HHWW7I44JO",
        apiKey: "48919e1dffc6e0ce4c0d6331343d2c0e",
        indexName: "px4",
        searchParameters: {
          facetFilters: [`version:${process.env.BRANCH_NAME}`],
        },
      },
      */
    },

    dynamicNavUrl:
      "https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/docs/.vitepress/navbar.json",
    dynamicNavInitial: navbarData.nav,

    // Discontinued pages and repaired links, used by old versions of the docs
    discontinuedProductsUrl:
      "https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/docs/.vitepress/discontinued_products.json",
    externalRedirectsUrl:
      "https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/docs/.vitepress/external_redirects.json",

    socialLinks: [
      { icon: "github", link: "https://github.com/PX4/PX4-Autopilot" },
    ],
  },

  async transformHead({ pageData }) {
    // Start with an empty array to accumulate all head tags
    const head = [];

    let canonicalUrlToAdd; // This will be undefined initially

    // Get value from frontmatter if defined
    // Assumed to be an absolute URL in the frontmatter
    const frontmatterCanonicalUrl = pageData.frontmatter?.canonicalUrl;
    if (frontmatterCanonicalUrl) {
      canonicalUrlToAdd = frontmatterCanonicalUrl;
    } else {
      // No frontmatter override, generate default based on site config
      // Hostname and base path used for adding canonical URLs to pages
      const hostname = "https://docs.px4.io/main/";

      let path = pageData.relativePath.replace(/\.md$/, "");

      if (path === "index") {
        path = ""; // For the homepage (index.md), the path is empty
      } else if (path.endsWith("/index")) {
        path = path.slice(0, -"/index".length); // For directory index pages (e.g., /my-folder/index.md -> /my-folder/)
      }

      // Ensure fullPath does not start with a slash (makes it relative to the root)
      const fullPath = path.startsWith("/") ? path.slice(1) : path;
      // Construct the default canonical URL using hostname with main base and path
      try {
        const url = new URL(fullPath, hostname);
        canonicalUrlToAdd = url.href;
      } catch (error) {
        // Fallback, though less robust
        canonicalUrlToAdd = `${hostname}${fullPath}`;
      }
    }

    // Add canonical link to accumulated head array
    if (canonicalUrlToAdd) {
      head.push(["link", { rel: "canonical", href: canonicalUrlToAdd }]);
    }

    // Build version-aware site URL for OG tags
    const branch = process.env.BRANCH_NAME || "main";
    const siteUrl = `https://docs.px4.io/${branch}`;

    // OG image — same image for all pages, but URL includes version base
    const ogImage =
      pageData.frontmatter.ogImage || `${siteUrl}/og-image.png`;

    // Build the actual page URL (version-aware, includes locale prefix)
    let ogPath = pageData.relativePath.replace(/\.md$/, "");
    if (ogPath === "index") ogPath = "";
    else if (ogPath.endsWith("/index"))
      ogPath = ogPath.slice(0, -"/index".length);
    const ogUrl = `${siteUrl}/${ogPath}`;

    // Open Graph
    head.push(
      [
        "meta",
        {
          property: "og:title",
          content: pageData.title || "PX4 Autopilot",
        },
      ],
      [
        "meta",
        {
          property: "og:description",
          content:
            pageData.description ||
            "Open-source flight stack for drones and autonomous vehicles.",
        },
      ],
      ["meta", { property: "og:url", content: ogUrl }],
      ["meta", { property: "og:image", content: ogImage }],
    );

    // Twitter Card
    head.push(
      [
        "meta",
        {
          name: "twitter:title",
          content: pageData.title || "PX4 Autopilot",
        },
      ],
      [
        "meta",
        {
          name: "twitter:description",
          content:
            pageData.description ||
            "Open-source flight stack for drones and autonomous vehicles.",
        },
      ],
      ["meta", { name: "twitter:image", content: ogImage }],
    );

    // Return head that will be merged.
    return head;
  },

  head: [
    [
      "script",
      {
        async: "",
        src: "https://www.googletagmanager.com/gtag/js?id=G-91EWVWRQ93",
      },
    ],
    [
      "script",
      {},
      `window.dataLayer = window.dataLayer || [];
      function gtag(){dataLayer.push(arguments);}
      gtag('js', new Date());
      gtag('config', 'G-91EWVWRQ93');`,
    ],
    // Open Graph
    ["meta", { property: "og:site_name", content: "PX4 Autopilot" }],
    ["meta", { property: "og:type", content: "website" }],
    ["meta", { property: "og:image:width", content: "1200" }],
    ["meta", { property: "og:image:height", content: "630" }],
    ["meta", { property: "og:image:type", content: "image/png" }],
    // Twitter Card
    ["meta", { name: "twitter:card", content: "summary_large_image" }],
  ],

  vue: {
    template: {
      compilerOptions: {
        isCustomElement: (tag) => tag === "lite-youtube",
      },
    },
  },
});
