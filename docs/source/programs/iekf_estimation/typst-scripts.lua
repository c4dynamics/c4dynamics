-- Pandoc's Typst writer glues a sub/superscript to the symbol after it:
-- [\omega]_\times \mathbf v becomes _timesupright(bold(v)), and
-- b^T \in R^3 becomes ^Tin, unknown Typst variables, so the PDF fails to
-- compile. An empty group after the script makes the writer emit a
-- separator. Applied at render time only, so the notebook source stays
-- plain LaTeX.
--
-- The empty group is not added when another script or a closing brace
-- follows (x_k^T keeps its meaning) or at the end of the formula.

local function script_end(s, i)
  -- s:sub(i, i) is the first character of the script argument; return the
  -- index of its last character.
  local c = s:sub(i, i)
  if c == "{" then
    local depth = 0
    for j = i, #s do
      local d = s:sub(j, j)
      if d == "\\" then
        -- skip the escaped character (e.g. \{ or \})
      elseif d == "{" and s:sub(j - 1, j - 1) ~= "\\" then
        depth = depth + 1
      elseif d == "}" and s:sub(j - 1, j - 1) ~= "\\" then
        depth = depth - 1
        if depth == 0 then return j end
      end
    end
    return #s
  elseif c == "\\" then
    local _, e = s:find("^\\%a+", i)
    return e or math.min(i + 1, #s)          -- \command, or \ + one symbol
  else
    return i                                 -- one character
  end
end

local function separate_scripts(s)
  local out, i = {}, 1
  while i <= #s do
    local c = s:sub(i, i)
    if c == "\\" then
      -- copy a command whole, so \_ or \^ are not taken for scripts
      local _, e = s:find("^\\%a+", i)
      e = e or math.min(i + 1, #s)
      out[#out + 1] = s:sub(i, e)
      i = e + 1
    elseif (c == "_" or c == "^") and i < #s then
      local j = i + 1
      while s:sub(j, j):match("%s") do j = j + 1 end
      local e = script_end(s, j)
      out[#out + 1] = c .. s:sub(j, e)
      local k = e + 1
      while s:sub(k, k):match("%s") do k = k + 1 end
      local nxt = s:sub(k, k)
      if nxt ~= "" and not nxt:match("[_^}']") then
        out[#out + 1] = "{}"
      end
      i = e + 1
    else
      out[#out + 1] = c
      i = i + 1
    end
  end
  return table.concat(out)
end

function Math(el)
  el.text = separate_scripts(el.text)
  return el
end
