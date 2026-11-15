-- The Table of Contents links to Jupyter-style heading anchors
-- (#1.-Setup, #Appendix-A:-Checks), which work on GitHub, in Jupyter and in
-- the nbsphinx HTML docs but are not labels in the typst/PDF render, where
-- they fail to compile. In the PDF, keep the link text and drop the link.
function Link(el)
  if el.target:sub(1, 1) == "#" then
    return el.content
  end
end
