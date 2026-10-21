export type KrlTokenType = "kw" | "comment" | "num" | "sys" | "directive" | "str" | "id" | "punct" | "ws";
export interface KrlToken {
  t: KrlTokenType;
  s: string;
}

const KEYWORDS = new Set(
  (
    "DEF END DEFDAT ENDDAT DEFFCT ENDFCT DECL GLOBAL PUBLIC BOOL INT REAL CHAR FRAME POS E6POS AXIS E6AXIS STRUC ENUM " +
    "LIN PTP CIRC LIN_REL PTP_REL CIRC_REL SPLINE ENDSPLINE SLIN SCIRC SPTP C_DIS C_VEL C_ORI C_PTP " +
    "TRIGGER WHEN DISTANCE PATH DELAY DO HALT WAIT SEC FOR TO STEP ENDFOR IF THEN ELSE ENDIF WHILE ENDWHILE LOOP ENDLOOP " +
    "REPEAT UNTIL SWITCH CASE DEFAULT ENDSWITCH EXIT GOTO RETURN CONTINUE INTERRUPT ON OFF TRUE FALSE NOT AND OR EXOR BAS EXT IN OUT"
  ).split(" "),
);

/** Light KRL tokenizer for display: keywords, comments, numbers, $system vars, &directives. */
export function tokenizeKrl(line: string): KrlToken[] {
  const out: KrlToken[] = [];
  if (/^\s*&/.test(line)) return [{ t: "directive", s: line }];
  let i = 0;
  const n = line.length;
  while (i < n) {
    const c = line[i];
    if (c === ";") {
      out.push({ t: "comment", s: line.slice(i) });
      break;
    }
    if (/\s/.test(c)) {
      let j = i + 1;
      while (j < n && /\s/.test(line[j])) j++;
      out.push({ t: "ws", s: line.slice(i, j) });
      i = j;
      continue;
    }
    if (c === '"') {
      let j = i + 1;
      while (j < n && line[j] !== '"') j++;
      out.push({ t: "str", s: line.slice(i, j + 1) });
      i = j + 1;
      continue;
    }
    if (c === "$" || c === "#") {
      let j = i + 1;
      while (j < n && /[A-Za-z0-9_.]/.test(line[j])) j++;
      out.push({ t: "sys", s: line.slice(i, j) });
      i = j;
      continue;
    }
    if (/[0-9]/.test(c) || ((c === "-" || c === "+" || c === ".") && /[0-9.]/.test(line[i + 1] ?? "") && !/[A-Za-z0-9_)]/.test(prevNonWs(out)))) {
      let j = i + 1;
      while (j < n && /[0-9.eE]/.test(line[j])) j++;
      out.push({ t: "num", s: line.slice(i, j) });
      i = j;
      continue;
    }
    if (/[A-Za-z_]/.test(c)) {
      let j = i + 1;
      while (j < n && /[A-Za-z0-9_]/.test(line[j])) j++;
      const w = line.slice(i, j);
      out.push({ t: KEYWORDS.has(w.toUpperCase()) ? "kw" : "id", s: w });
      i = j;
      continue;
    }
    out.push({ t: "punct", s: c });
    i++;
  }
  return out;
}

function prevNonWs(tokens: KrlToken[]): string {
  for (let k = tokens.length - 1; k >= 0; k--) if (tokens[k].t !== "ws") return tokens[k].s.slice(-1);
  return "";
}
