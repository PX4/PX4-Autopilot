/**
 * Adds the "Discontinued" badge and notice below the title of every page.
 * The component shows nothing unless discontinued_products.json lists the page.
 * It must be on every page so that a version that is already published can show
 * products discontinued later.
 *
 * Pages that are listed when the docs are built get the notice in their HTML.
 */
export default function discontinuedPlugin(md, pages) {
  md.core.ruler.before("normalize", "discontinued", (state) => {
    if (state.inlineMode || !state.env?.relativePath) return;
    // Redirects have no content to add the notice to
    if (state.src.includes("<Redirect ")) return;

    const page = state.env.relativePath.replace(/^[^/]+\/|\.md$/g, "");
    let attrs = "";
    if (pages[page]) {
      // The name and URL of the product are not shown
      const { name, productUrl, ...entry } = pages[page];
      attrs = ` entry="${md.utils.escapeHtml(JSON.stringify(entry))}"`;
    }

    // The title, and the line of badges below it if there is one
    state.src = state.src.replace(/^(# .*)(?:\s*\n(<Badge .*))?$/m, (_, title, badges) => `${title}\n\n${badges ? `${badges} ` : ""}<Discontinued badge${attrs} />\n\n<Discontinued${attrs} />\n`);
  });
}
