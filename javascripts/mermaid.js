document.addEventListener("DOMContentLoaded", function () {
  if (typeof mermaid === "undefined") {
    return;
  }
  mermaid.initialize({ startOnLoad: false, theme: "default", securityLevel: "loose" });
  var blocks = document.querySelectorAll("pre code.language-mermaid");
  blocks.forEach(function (codeBlock) {
    var pre = codeBlock.parentElement;
    var container = document.createElement("div");
    container.className = "mermaid tex2jax_ignore";
    container.textContent = codeBlock.textContent;
    pre.parentNode.replaceChild(container, pre);
  });
  mermaid.run({ querySelector: ".mermaid" });
});
