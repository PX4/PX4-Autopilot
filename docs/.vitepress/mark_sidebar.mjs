/**
 * Adds "✘" to the sidebar titles of discontinued products. Used when the docs
 * are built, and by old versions when they load the latest list.
 */
export function markSidebar(items, products) {
  return items.map((item) => {
    // "/en/sensor/teraranger.html" is listed as "sensor/teraranger"
    const page = item.link?.match(/^\/[^/]+\/(.*)\.html$/)?.[1];
    const mark = products[page]?.status === "discontinued" && !item.text.startsWith("✘");
    return {
      ...item,
      ...(mark && { text: `✘ ${item.text}` }),
      ...(item.items && { items: markSidebar(item.items, products) }),
    };
  });
}

// Marks the sidebar for every language
export function markSiteSidebars(site, products) {
  const mark = (config) => (config?.sidebar ? { ...config, sidebar: markSidebar(config.sidebar, products) } : config);
  return {
    ...site,
    themeConfig: mark(site.themeConfig),
    locales: Object.fromEntries(Object.entries(site.locales).map(([key, locale]) => [key, { ...locale, themeConfig: mark(locale.themeConfig) }])),
  };
}
