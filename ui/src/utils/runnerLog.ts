/**
 * Whether a console line reports a problem. Runs also print results such as
 * "Final Pos Error: 0.001 m", which are not failures.
 */
export function isErrorLine(line: string): boolean {
  return (
    /\b(traceback|exception|failed)\b/i.test(line) ||
    /\b\w*Error: /.test(line.replace(/\b(pos|ang|vel|position|angular|velocity|angle)\s+error: /gi, '')) ||
    /^\W*error\b/i.test(line) ||
    /\bERROR\b/.test(line)
  );
}

export function isWarningLine(line: string): boolean {
  return /\bwarn(ing)?\b/i.test(line) || /\w+Warning: /.test(line);
}
