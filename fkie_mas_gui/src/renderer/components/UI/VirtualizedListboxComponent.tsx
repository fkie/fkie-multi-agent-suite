import { Children, createContext, forwardRef, isValidElement, type RefObject, useContext } from "react";
import { List, type ListImperativeAPI, type RowComponentProps } from "react-window";

const MAX_VISIBLE_ITEMS = 8;
const ITEM_SIZE = 36;

type AutocompleteOptionProps = React.HTMLAttributes<HTMLLIElement> & {
  style?: React.CSSProperties;
};

type AutocompleteOptionElement = React.ReactElement<AutocompleteOptionProps>;

type RowExtraProps = {
  items: AutocompleteOptionElement[];
};

/**
 * Gives the parent component access to the imperative list API (scrollToRow).
 */
export const ListboxApiContext = createContext<RefObject<ListImperativeAPI | null> | null>(null);

// Row component for react-window v2: receives index, style and the custom rowProps
function OptionRow({ index, style, items }: RowComponentProps<RowExtraProps>): React.ReactElement | null {
  const optionElement = items[index];
  if (!optionElement) {
    return null;
  }
  const prevStyle: React.CSSProperties = optionElement.props.style ?? {};

  return cloneOption(optionElement, { ...prevStyle, ...style });
}

function cloneOption(element: AutocompleteOptionElement, style: React.CSSProperties): React.ReactElement {
  return { ...element, props: { ...element.props, style } } as React.ReactElement;
}

export const VirtualizedListboxComponent = forwardRef<HTMLDivElement, React.HTMLAttributes<HTMLElement>>(
  function VirtualizedListboxComponent(props, ref) {
    const { children, ...other } = props;
    const listRef = useContext(ListboxApiContext);

    // Remove MUI internal prop, it must not reach the DOM
    const { ownerState: _ownerState, ...listProps } = other as React.HTMLAttributes<HTMLElement> & {
      ownerState?: unknown;
    };

    const items: AutocompleteOptionElement[] = [];
    for (const child of Children.toArray(children)) {
      if (isValidElement(child)) {
        items.push(child as AutocompleteOptionElement);
      }
    }

    const itemCount = items.length;

    return (
      <div ref={ref}>
        <List
          {...listProps}
          listRef={listRef ?? undefined}
          role="listbox"
          rowComponent={OptionRow}
          rowCount={itemCount}
          rowHeight={ITEM_SIZE}
          rowProps={{ items }}
          overscanCount={5}
          style={{
            ...listProps.style,
            height: Math.min(MAX_VISIBLE_ITEMS, itemCount) * ITEM_SIZE,
            width: "100%",
            padding: 0,
          }}
        />
      </div>
    );
  }
);
VirtualizedListboxComponent.displayName = "VirtualizedListboxComponent";

export default VirtualizedListboxComponent;
