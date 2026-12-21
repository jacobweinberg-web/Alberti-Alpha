import { createFileRoute } from "@tanstack/react-router";
import { PlanningChecklistSettings } from "../components/settings/PlanningChecklistSettings";

export const Route = createFileRoute("/_chat/settings/checklist")({
  component: PlanningChecklistSettings,
});
