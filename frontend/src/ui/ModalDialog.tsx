import { useLayoutEffect, useRef, type ReactNode } from "react";

export interface ModalDialogProps {
  /** Id of the heading that names the dialog. */
  labelledBy: string;
  className: string;
  testId: string;
  /** Called for Escape and for a press outside the dialog. */
  onClose: () => void;
  children: ReactNode;
}

/** A native modal dialog: the browser keeps focus inside it and the page behind it inert. */
export function ModalDialog({
  labelledBy,
  className,
  testId,
  onClose,
  children,
}: ModalDialogProps) {
  const ref = useRef<HTMLDialogElement | null>(null);

  // A layout effect closes the dialog while it is still on the page, which returns the focus
  useLayoutEffect(() => {
    const dialog = ref.current;
    dialog?.showModal();
    return () => dialog?.close();
  }, []);

  return (
    <dialog
      ref={ref}
      className={`obs-dialog ${className}`}
      aria-labelledby={labelledBy}
      data-testid={testId}
      onCancel={(e) => {
        e.preventDefault();
        onClose();
      }}
      onPointerDown={(e) => {
        // The content fills the dialog, so only the backdrop reports the dialog itself
        if (e.target === e.currentTarget) onClose();
      }}
    >
      {children}
    </dialog>
  );
}
