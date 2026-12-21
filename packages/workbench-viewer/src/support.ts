import type * as Rapier from "@dimforge/rapier3d-compat";

/** Fraction of upward contact impulse carried by an assembly through loose bodies.
 * A single root can also trace a mechanism's load path down to the floor. */
export function supportShares(
  world: Rapier.World,
  loose: ReadonlySet<Rapier.RigidBody>,
  assembly: readonly Rapier.RigidBody[],
  downward?: (body: Rapier.RigidBody) => number,
  initial = false,
  root?: Rapier.RigidBody,
): Map<Rapier.RigidBody, number> {
  type Body = Rapier.RigidBody;
  const contacts = new Map<Body, { direct: number; supports: Map<Body, number>; load: number }>();
  const visited = new Set<Body>();
  const visit = (payload: Body) => {
    if (visited.has(payload)) return;
    // Break cycles in wedged stacks. Never count the same load through itself.
    visited.add(payload);
    const supports = new Map<Body, number>();
    let carried = 0;
    let total = 0;
    const record = (parent: Body | null, impulse: number) => {
      if (!parent || impulse <= 0) return;
      total += impulse;
      if (assembly.includes(parent)) carried += impulse;
      else if (loose.has(parent)) supports.set(parent, (supports.get(parent) ?? 0) + impulse);
    };
    for (let index = 0; index < payload.numColliders(); index++) {
      const collider = payload.collider(index);
      if (collider.isSensor()) continue;
      if (initial) {
        // At rest before the first step there are no impulses yet. Divide the
        // initial load between touching supports by upward normal component.
        world.forEachCollider((other) => {
          if (other.parent() === payload || other.isSensor()) return;
          const p = collider.translation();
          const contact = other.contactShape(collider.shape, p, collider.rotation(), 0);
          if (!contact || contact.distance > 0) return;
          // Rapier's normal at exact tangency can be orthogonal to the
          // support. Probe slightly inside only after confirming contact.
          p.z -= world.integrationParameters.allowedLinearError;
          const seated = other.contactShape(collider.shape, p, collider.rotation(), 0);
          if (seated) record(other.parent(), seated.normal1.z);
        });
        continue;
      }
      world.contactPairsWith(collider, (other) => {
        const parent = other.parent();
        world.contactPair(collider, other, (manifold, flipped) => {
          const up = manifold.normal().z * (flipped ? 1 : -1);
          if (up <= 0) return;
          for (let i = 0; i < manifold.numContacts(); i++) {
            record(parent, up * manifold.contactImpulse(i));
          }
        });
      });
    }
    for (const [support, impulse] of supports) {
      visit(support);
      if (contacts.has(support)) supports.set(support, impulse / total);
      else supports.delete(support);
    }
    contacts.set(payload, {
      direct: total > 0 ? carried / total : 0,
      supports,
      load: downward?.(payload) ?? 1,
    });
  };
  if (root) visit(root);
  else for (const payload of loose) visit(payload);

  // A push on a lower piece can unload the whole stack. Propagate compression
  // from the top first so last step's contacts can never carry tension.
  if (downward) {
    for (const { load, supports } of Array.from(contacts.values()).reverse()) {
      if (load > 0) {
        for (const [support, fraction] of supports) contacts.get(support)!.load += load * fraction;
      }
    }
  }
  const shares = new Map<Body, number>();
  for (const [payload, { load, direct, supports }] of contacts) {
    let share = 0;
    if (load > 0) {
      share = direct;
      for (const [support, fraction] of supports) share += fraction * shares.get(support)!;
    }
    shares.set(payload, share);
  }
  return shares;
}
