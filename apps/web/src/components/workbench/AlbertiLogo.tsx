import type { SVGProps } from "react";

/** The Alberti logo: the compass mark in the accent colour, then the wordmark in the text colour. */
export function AlbertiLogo(props: SVGProps<SVGSVGElement>) {
  return (
    <svg
      {...props}
      viewBox="27 14 472 108"
      fill="none"
      strokeWidth="12"
      strokeLinecap="round"
      strokeLinejoin="round"
      xmlns="http://www.w3.org/2000/svg"
    >
      <g transform="translate(14 10)" className="text-primary" stroke="currentColor">
        <path d="M60 24 L25 102" />
        <path d="M60 24 L95 102" />
        <path d="M37.6 74 A 55 55 0 0 0 82.4 74" />
        <circle cx="60" cy="22" r="10.5" fill="currentColor" stroke="none" />
      </g>
      <g transform="translate(150 8)" stroke="currentColor">
        <path
          transform="translate(0 0)"
          d="M48 76 A24 24 0 1 1 0 76 A24 24 0 1 1 48 76 M48 52 V100"
        />
        <path transform="translate(70 0)" d="M0 28 V100" />
        <path
          transform="translate(92 0)"
          d="M0 28 V100 M48 76 A24 24 0 1 1 0 76 A24 24 0 1 1 48 76"
        />
        <path transform="translate(162 0)" d="M0 76 H48 A24 24 0 1 0 40.06 93.84" />
        <path transform="translate(232 0)" d="M0 52 V100 M0 76 A24 24 0 0 1 36 55.2" />
        <path transform="translate(284 0)" d="M12 34 V82 A18 18 0 0 0 30 100 M0 52 H30" />
        <path transform="translate(336 0)" d="M0 52 V100" />
        <circle cx="336" cy="30" r="8" fill="currentColor" stroke="none" />
      </g>
    </svg>
  );
}
