import { MenuItem, Select } from "@mui/material";
import { useEffect, useMemo, useState } from "react";

import { useRosContext } from "@/renderer/hooks/useRosContext";
import { Provider } from "@/renderer/providers";

interface ProviderSelectorProps {
  defaultProvider: string;
  setSelectedProvider: (providerId: string) => void;
  /** Optional provider filter. Must be a stable reference (module level function or useCallback). */
  filter?: (provider: Provider) => boolean;
}

export default function ProviderSelector(props: ProviderSelectorProps): React.JSX.Element {
  const { defaultProvider = "", setSelectedProvider = (): void => {}, filter } = props;
  const rosCtx = useRosContext();
  const [currentProvider, setCurrentProvider] = useState<string>(defaultProvider);
  const [providerNames, setProviderNames] = useState<{ name: string; id: string }[]>(
    defaultProvider ? [{ name: rosCtx.getProviderName(defaultProvider), id: defaultProvider }] : []
  );

  const providers = useMemo(
    () => (filter ? rosCtx.providers.filter(filter) : rosCtx.providers),
    [rosCtx.providers, filter]
  );

  useEffect(() => {
    const provNames: { name: string; id: string }[] = [];
    let hasLocal = false;
    let newSelectedProvider = "";
    if (providers.length === 1) {
      // select the first host if only one is available
      const currProv = providers[0];
      provNames.push({
        name: currProv.name(),
        id: currProv.id,
      });
      newSelectedProvider = currProv.id;
    } else {
      // get all connected hosts and select the first local host
      for (const prov of providers) {
        if (currentProvider === "") {
          if (prov?.isLocalHost && !hasLocal) {
            hasLocal = true;
            newSelectedProvider = prov.id;
          }
        } else if (currentProvider === prov.id) {
          newSelectedProvider = currentProvider;
        }
        provNames.push({ name: prov.name(), id: prov.id });
      }
    }
    provNames.sort((a, b) => -b.name.localeCompare(a.name));
    if (newSelectedProvider !== currentProvider) {
      // current provider is not in the name list, add to avoid warnings
      provNames.push({ name: currentProvider, id: currentProvider });
    }
    setProviderNames(provNames);
    setCurrentProvider(newSelectedProvider);
  }, [currentProvider, providers]);

  // inform about new provider
  useEffect(() => {
    setSelectedProvider(currentProvider);
  }, [currentProvider]);

  return (
    <Select
      autoWidth={false}
      value={currentProvider}
      onChange={(event) => {
        // wait before changing provider
        // it prevents React to render too early child components
        setTimeout(() => {
          setCurrentProvider(event.target.value);
        }, 200);
      }}
      size="small"
      displayEmpty
    >
      {providerNames.map((item) => {
        return (
          <MenuItem key={item.id} value={item.id}>
            {item.name}
          </MenuItem>
        );
      })}
    </Select>
  );
}
