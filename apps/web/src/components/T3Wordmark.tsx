import type { SVGProps } from "react";

// Upstream's component name is kept so its call sites merge cleanly; the drawing is the Alberti mark.
export function T3Wordmark(props: SVGProps<SVGSVGElement>) {
  return (
    <svg {...props} viewBox="17 9 86 101" xmlns="http://www.w3.org/2000/svg">
      <g
        fill="none"
        stroke="currentColor"
        strokeWidth="12"
        strokeLinecap="round"
        strokeLinejoin="round"
      >
        <path d="M60 24 L25 102" />
        <path d="M60 24 L95 102" />
        <path d="M37.6 74 A 55 55 0 0 0 82.4 74" />
      </g>
      <circle cx="60" cy="22" r="10.5" fill="currentColor" />
    </svg>
  );
}
