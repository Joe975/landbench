// Which of a model's versions count. `turns` is run.json's list; a turn without code has no practice score.

/** The first version that held code, and the one that is scored: the best in practice, the earlier one if two are level. */
export function versions(turns) {
  const tried = turns.filter((t) => t.practice !== undefined);
  return { first: tried[0] ?? null, best: tried.reduce((a, b) => (a && a.practice >= b.practice ? a : b), null) };
}

/** A run that was stopped, from its saved files: what has been said so far, and the message that had no answer yet. */
export const sofar = (turns, read) => ({ history: turns.map(({ turn }) => ({ asked: read(`${turn}-asked.md`), reply: read(`${turn}-reply.md`) })), message: read(`${turns.length}-asked.md`) });

/** Nothing is left to gain: no later version could replace this one. */
export const settled = (turns) => (versions(turns).best?.practice ?? 0) >= 100;
