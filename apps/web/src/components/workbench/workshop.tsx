import { createContext, use, useState, type ReactNode } from "react";

const Workshop = createContext<{
  open: boolean;
  setOpen: (open: boolean) => void;
} | null>(null);

/** One launch per app window. Navigating between drafts must not reopen the board. */
export function WorkshopProvider({ children }: { children: ReactNode }) {
  const [open, setOpen] = useState(true);
  return <Workshop value={{ open, setOpen }}>{children}</Workshop>;
}

export function useWorkshop() {
  return use(Workshop);
}
